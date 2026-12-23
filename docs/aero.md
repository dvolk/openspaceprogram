# The air, and what this model does with it

Reference, not a spec. Three kinds of statement live here, labelled because they carry different
weight:

1. **What the code does.** Spot-checked against the tree on 2026-12-02, each naming the file or
   symbol that enforces it. This is the part that rots: if you change a law, change its sentence in
   the same commit. A map that lies is worse than no map — it gets quoted.
2. **Decisions, with the reason.** Dated, and revocable on purpose. They are here so the *reason*
   survives, not so the answer is permanent. Re-open one by disagreeing with the reason, not by
   ignoring the file.
3. **Habits.** What verifying anything here looks like. Not aero-specific.

It exists because rules like these used to live only in gitignored `tmp/aero/`, ungreppable,
unblameable, and gone after the next `tmp/` clean (#1354). The order of work is the tracker's job
(`python3 utils/tea.py ls`); per-airframe design points belong to `res/ships/README.md`; the aero
programme's staged plan is `reports/aerodynamics-roadmap2026_12_02/`. Older dated notes are under
`reports/` as snapshots of how things were — `reports/aero_worklog_2026_11_09.txt` is the densest
one, and it is a quarry rather than a rulebook: three weeks of work landed after it, and some of
its rules are now false.

---

## 1 · What the code does

### The force pipeline

- Lift is **per part, in the part's own mount frame**, feeling `airRelativeVel + ω × r` and its own
  `q`. `drag.h::localFlow` is the one composition of those two — nothing else may add them.
- Section slope 6.0/rad (`PartDef::cl`, which most shipped surfaces author), drooping from
  `stall_angle`, zero past `2 × stall_angle`. `liftSlopeMach` folds compressibility into that one
  number, so lift, control authority and rate damping inherit it rather than carrying it.
- A surface's drag bill has **two halves — form CdA and induced CdA**, printed apart
  (`lastSurfCdA`, `lastInducedCdA`). Billing form alone under-reports a lifting airframe at cruise
  (#730).
- Induced drag is billed **once per lifting system, at that system's aspect ratio**, then
  distributed to each panel's mount by its own `q`: two co-planar panels are one AR-4 wing, not two
  AR-2 wings (`drag.h::LiftingSystem`, #556).
- One attitude frame: `attitudeRef()`. Every law, the stick and every printed heading ask it.
- `applyAeroForce`'s `rho < constants.h:kRhoFloor` return sits ahead of the geometry refresh, the
  AeroFrame, both silhouette loops and the surface bill, so inside the force path it is the one
  "there is no air" decision. It is *not* the only place the game decides about air: the T/p/a/q
  readouts are deliberately filled before it, both spawn doors reuse the same floor,
  `Atmosphere::physical()` and `--drag-cd 0` sit further ahead, and rails and science decide by
  altitude (`inAtmosphere`).
- With `ω = 0` the per-surface sweep is exactly zero (`test_drag.cpp`, #487's pin). That pin covers
  `localFlow` only — the whole-hull law has since grown wave cd, side strips, body lift and the
  supersonic anchor mix, so a row-diff oracle for a hull change has to be named, not assumed.

### Mach, and the two anchor sets

- ONE `flowMach` read per surface per pass.
- `waveCd` adds an **absolute cd to the two chordwise anchors only** — never to the broadside or the
  spanwise edge share, because those are not a section meeting the flow chordwise.
- A body's cd **does** read Mach: a second per-axis anchor set (`drag_forward_sup`, `drag_side_sup`,
  `drag_backward_sup`) joined to the subsonic one by `regimeMix` over the same band in every law
  (#635, 2026-11-26). 62 of the 87 catalogued parts author it. An anchor of 0 means **unauthored —
  inherit the subsonic anchor**, never "no drag at speed".
- What stays refused is an **invented multiplier** on the subsonic anchors, and a lifting or steering
  part may not author `*_sup` at all (`load_parts_catalog`) — a parsed-and-stored number nothing
  reads is worse than an error.
- Know before designing on top of this: the join is a ramp, while a real blunt body **steps**
  (#1210), and the band's shape is unfitted (#1212).

### Hull drag: silhouette, weighting, bill

- The silhouette is the **union** of part silhouettes, keyed on flow direction and filled one node
  per substep, a miss falling back to the exact pass. Mach is deliberately not a cache key.
- The cd is the mean over the area each part **contributes to that union** — an occlusion partition
  (#945), so the credits sum to the ship's own figure: `SUM(part CdA) == cdNumShip`. (The pre-#945
  state — arm from each part's projected centroid while the weighting summed areas — was #514, and
  it is closed.)
- The force is `drag_cd × cd × area`, and **`drag_cd` defaults to 1.2** (`cli.h`), applied on top of
  what a part authors, while `Cd=` logs the raw product. That is why the generator divides its
  physical cd table by 1.2, and why supersonic anchors are capped at `1.35 / 1.2`.
- The force lands at the silhouette's centre of pressure, feeling the flow *there*. Hull crossflow
  (`SideCdA`, #947) and hull lift (`BodyCdA`, #1097) are separate bills with separate levers, gated
  on complementary fractions of the same silhouette polygon.
- Each of those levers is printed twice (`SideCp`/`BodyCp` and, since 2026-12-03 and #1373,
  `SideArm`/`BodyArm`). The Cp pair is the signed station along the NOSE (+ ahead), which is what a
  stability argument adds; the Arm pair is that family's torque over its own force, which is what a
  torque was bought with — per unit q, so the air's density cancels out of it. The Arm is
  deliberately **not** the magnitude of the bill-weighted offsets: on the tanker broadside bed's
  first row that reads **1.48 m**, where the same family's `q × 1.000 m^3` over a `23.98 m²` net
  force says **0.042 m**, because most of that offset lies along a flow it cannot turn.
- The two columns bracket nothing. On `flight/947-a` 20 of its 25 numeric rows print the same number
  to 2 dp and five part company — worst `t=39.8` (`Cp −0.19`, `Arm 0.66`) and `t=59.8`
  (`−1.82 / 2.30`); a posed −60° hull prints `BodyCp −1.00` against `BodyArm 0.19`. So `Arm` is
  not `|Cp|` with the missing half added back; it is a different question.
- `Arm` **dashes** when the family has nothing to quote, which leaves a printed `0.00` meaning
  exactly what it says — that family's torque is nil against its own force. Two floors in
  `applyAeroForce`: the `1e-9 m²` **residue** floor the Cp columns already used, and a
  **relative** floor — more than half the family's bill has to survive as a *net* force,
  because torque-over-net-force is a lever only while the family has one line of action. The
  residue floor is not ceremony: the two-hull polar of `flight/1380-b` bills `BodyCdA`
  1.7e-16 at alpha 0 and that quotient is 0.1506 m — a lever out of dust. A relative floor
  alone never catches it, since a dust bill scales its own threshold down.
- The relative floor's case is the xr2 polar at alpha 0 / beta 0 / **rate** +1 rad/s — 0.595 m²
  billed, 0.262 m² (44%) net, so its 2.197 m³ over that denominator reads **8.39 m** of "lever"
  beside `SideCp −1.91`. Half the bill is a judgement, not a gap in the data: measured over
  EVERY aero pass, `flight/947-a`'s 96 214 passes split 95 151 at ≥0.95 (max 1.0000) / 990 in
  between / 73 below half (min 0.041), and the tanker bed's 8667 split 8602 / 37 / 28 (min
  0.097). Substeps fill the continuum and almost none of them are printed; the dash is what
  keeps the printed row honest. `flight/1373-a` pins the dashed row, its four siblings that do
  carry arms (0.956..0.970 of their bills) and a 4 m absurdity ceiling; mutation-tested by
  lowering the floor to 1/20 of the bill — `SideArm 8.39225056` comes back and exactly those
  two pins go red, the other five rows unchanged to the last digit — and by raising it to
  0.97, which reddens the armed-count and armed-neighbours pins. Rate rows are also where "Arm × q × the family's
  CdA column equals that family's share of `tauP`" stops holding, because each part is struck in its
  own `w × r` sweep flow (#483) rather than one q.
- `flight/1097-a` now pins the arm itself: `<= 0.045` against the section's swept 0.0437 m and
  `>= 0.02`, measured 0.00 ×6, 0.01 ×3, 0.02 ×1, 0.03 ×3 over its 13 rows. The floor answers to
  geometry, not to a coefficient: making the section point-symmetric (one vertex — the aft chine
  from `(-2.0,-0.05)` to `(-2.0,+0.05)`) prints `BodyArm 0.00` on every row and zeroes all three
  torque columns while still billing `BodyCdA` 0.13..3.04.
- The **axial** family got the same readout on 2026-12-04 (#1387): `CpLArm` (the hull union's axial
  force at cp) and `FormArm` (that force plus every surface's planform force at its mount — the
  family `FormCp` weights by area). Its gap is the widest in the row, because this force points
  **along the flow**, so `dot(r, nose)` is the part of the offset that produces no moment at all:
  the xr2's posed polar reads `CpL +4.72 m` against `CpLArm 0.178` (and `FormCp 3.77` against
  `FormArm 0.113`). The station is also blind to the rotation it is usually invoked for — hold
  alpha at 0 and `CpL` is the same `4.7189026` m at rate 0, 1, 2 and 4 rad/s, while the lever
  reads 0.178, 0.062, 0.301, 0.770 m (not monotone in the rate) and `tauP` runs −12 758 →
  −56 651 N m. That growth is #486's hull damping: the
  cp sits 4.7 m off the COM, so a pitch rate carries it through the air at 4.7 m/s per rad/s and
  tilts the flow the hull is struck in.
- What the column is *for* is the ledger: `CpLArm × q × drag_cd × Cd × A` is that family's torque,
  exactly at rate 0 — the `1.2` is `drag_cd`'s default, because `Cd=` and `A=` log the raw hull
  product while the force charges `drag_cd ×` them. On the tanker's posed polar (mach 0.25, beta 0,
  alpha 0..90 in steps of 15), **on its rate-0 rows from alpha 15 up**, the axial family buys
  **43..84% of `tauP`** off a 0.045..0.244 m
  lever against 60..86 kN of force — 20 238 of the alpha 60 row's 28 048 N m — while that row's
  `CpL +0.0370` forecasts a rounding error. Its alpha 0 row prints `CpL +0.2076` beside
  `CpLArm 4.25e-11` and `tauP 2.5e-06`: #1373's dash rule arriving on the axial column, where a
  printed zero is a reading rather than an absence. Away from rate 0 the product stops being an
  identity: a rate row divides each part by the q at its own mount (#483), while the CSV prints one
  COM `q`, so `flight/1387-a`'s rate-row share pins are quoted against that `q` and are estimates
  with tens-of-percent slack, not closures.
- A hull with no lifting or steering surface bills the two axial families as one, so `CpLArm` and
  `FormArm` print the same number (tanker: `0.243918378` both, and `CpL == FormCp` bit-for-bit on
  every row — `flight/1387-b`); the xr2's wings' planform bill splits 0.178 from 0.113. For this
  pair the **relative** floor can only bite through the sweep: at one flow every axial force is
  PARALLEL (their mutual offset is what turns them), so the family's net force *is* its bill sum —
  pinned on a non-rotating bench in `tests/test_aerosweep.cpp`, where the mixed-ship rig's hull
  family measures 4 300 N summed with sign and 4 300 N summed as magnitudes, and the
  union-plus-planform family 7 069 N both ways.
- The ratio between an axial station and an axial lever is a property of the POSE, not of the law,
  and the first cut of #1387 got that backwards in four files — it cited the tanker's *broadside*
  bed as where CpL and the lever part company. Measured, dead broadside they are the same length
  (`CpL −0.0454170723` against `CpLArm 0.0454170723`): with the nose across the flow,
  `dot(r, nose)` *is* the offset across the flow line. Head-on the tanker prints station 0.2076 m
  against lever 4.25e-11, and at alpha 45..75 the lever is the longer one (0.164/0.244/0.157 m
  against 0.129/0.037/0.037 m). So every gap pin names the poses it speaks for; `flight/1387-b`
  pins the equality, the reversal and the one-family identity, and its mutation record says out
  loud that this bed cannot see the planform split (Profile=0 on every row) — the xr2 bed can.
- `flight/1387-a` pins the polar side — the 26× gap, a `CpL` that does not move across four rate
  rows, a lever that more than doubles by rate 4, the ledger at 5.0% head-on (0.0496 measured) and
  48..60% at 2..4 rad/s at alpha 10, and a 4 m ceiling — scoped where each claim belongs, since
  none of them is pose-free. `tests/test_aerosweep.cpp` recomputes both columns from
  `lastForceVecs` kinds `kForceDrag`/`kForceSurfDrag` rather than from a second estimate of them.
  Three mutations run against those pins: `CpLArm` made into the station (4 pins + 7 unit pins
  red); the planform bill dropped from `FormArm`'s family (exactly the two "not one column" pins
  + 2 unit); the hull's axial moment arm dropped (the column prints 0.00 everywhere — the rate,
  ledger and `CpLArm > FormArm` pins red, both station pins green, which is what says the station
  pins are not what carries the damping story).
- The lever does not run away with the rate, it converges: on the xr2 at alpha 0 it reads 0.178 /
  0.770 / 1.632 / 2.891 / 3.994 m at 0 / 4 / 8 / 16 / 32 rad/s. At 32 rad/s the sweep flow at cp
  (4.7 m × 32 = 151 m/s against a ~100 m/s free stream) swamps the free stream, so each part's
  axial force points along `w × r` and the lever walks back toward the station it had left —
  which is the same reason it agrees with the station broadside, and why `CpLArm ≤ 4 m` is pinned
  on rows at rate ≤ 4 rather than across any ladder. 32 rad/s is five revolutions a second; no
  flown hull gets there, and the row is a law probe, not a flight condition.
- The harness half of #1387: `e2e/run.py`'s `[drag]` row regex now refuses a line where any metre
  column (`CpL`, `FormCp`, `SM`, `SideCp`, `BodyCp`, and the four `*Arm`s) spells neither
  `number m` nor a bare dash. Before that, `SideArm=-nan m` matched the *dash* arm of an optional
  group — and since every tail group is optional, it took `BodyArm`, `CpLArm` and `FormArm` down
  with it, so a case pinning `d.get("sidearm") is None` agreed with a blow-up it was written to
  refuse. Refusing the line is the shape #408's dropped-row guard already names; `--self-test`
  plants all six misspellings (`-nan`, `+0.05`, `nan`, `-inf`, `near`, `1.2e+05`) and goes red if
  the guard is deleted.

### Control surfaces: deflection only, and they pay

- There is **no alpha term and no surface pitching moment**. Therefore `ALPHA = 0` is the only pitch
  equilibrium for a symmetric part, so a stable airframe needs an **aft download** — i.e. tail
  incidence. On a surface mount the shipdef/save `"roll"` IS incidence; a 180° twin needs the
  opposite sign.
- Trim = shipdef/save + the part's slider, always inside the part's own travel. A hinge rate limit
  is real travel, not a cosmetic delay: `drag.h::hingeSlew`, default **600 deg/s**
  (`shipdef.h:kDefaultHingeRateDeg`), which no shipped part overrides.
- A mis-rigged surface (zero rig lever) is asked for **no travel at all** and therefore bills no
  force; the load-time check for it is still owed (#509).
- `load_parts_catalog` refuses `lift_area > 0 && control_area > 0`, refuses `body_lift` on a
  surface, and refuses `control_area` without `max_deflection`. Read the loader's refusals before
  mutating a def to make a test move.

### Hull lift and the pair it must travel with

`body_lift` (`drag.h::bodyLiftCdA`) is a signed anchor billed ⊥ the FLOW at the part's projected
silhouette centroid. Default 0: a family opts in **WITH re-fitted drag anchors**, because `drag_side`
already bills a crossflow pressure share (`partCd`'s `drag_side × (1 − c²)` weight) and opting in
without re-fitting over-charges pressure. `test_aerosweep`'s `test_the_lifting_body_pair_is_fitted`
enforces both halves. #1109's finding matters for anyone extending this: for a mount-centred part
the lever term of the pitching moment is exactly zero, so the shipped hull slope says nothing about
**static margin** — an opt-in that only re-fits drag has not established that the airframe still
returns to trim.

The kernel bills `visible`, the silhouette the part shows THIS instant, so a thick section's
low-alpha hull lift goes like alpha, not alpha squared (#1141, decided 2026-12-03). The extra is
the part's thickness, which a flat plate — `A(0) = 0` — cannot have, so `2 sin^2 a` is only a
yardstick at the broadside peak, never per alpha. The fineness ratio is ONE
number per def, and any per-family band has to be a function of it (amended 2026-12-03, #1383:
it is not even one number — 7 of the 74 meshed hull defs are SLABS, `wide/thin >= 3` with the
chord along the part's own +Z, whose fineness is thickness/chord and whose span is an aspect
ratio. `liftbody_4m` reads lr 0.55 while its section is t/c 0.27 at AR 1.82. `utils/aero_fineness.py`
labels which question each def is asking; a law of lr is silent about the slabs and vice versa).
The face probe prints both
ends: `make aero-faceprobe`, then `build/linux-v2-znver3/tools/aero_faceprobe --part NAME` gives
the `fwd` (flow → −Z, i.e. α 0) and `side` (flow → −X, α 90) `proj` silhouette columns. Across
the 86 defs that carry a mesh `fwd/side` runs **0.030** (`solar_panel`: 0.12 m² edge-on against
4.00 broadside, #1453; `ladder` was 0.050) to **6.24** (every r1.5-and-up disc — `nose_cap`,
`mono_tank_r1.5`, `decoupler_r1.5`),
so no single plate coefficient prices both. Re-billing on the broadside was the other option and
is the worse one: it would move each part's bill by `side/fwd`, which runs 0.16 on the discs to
**20 on a ladder** — the biggest lift bills would land on the thinnest parts, which carry the
longest lever.

The same probe prints a signed low-alpha **lift slope** (`cl = bias + slope × α` over 1-6°), and
**it is a diagnostic, not a source for `body_lift`** — the trap is that it looks like a number to
author. Its reference is the struck projected area at that angle (what the pass bills as
`visible`) and its direction is `bodyLiftForce`'s own `ahat`, so it *is* in `body_lift`'s units;
but Newtonian impact theory has no viscosity, no circulation and no leeward suction, so over a
closed body at low alpha it gets the **sign** wrong. Measured 2026-12-03 over the 74 hull defs
with a mesh: 64 slopes negative (median −1.525), and the sign tracks the front face — all 57
flat-fronted defs negative, all 9 pointed ones positive (`nose_cone_r1h3` +1.576, capsules
+1.268, `gear` +1.712). A blunt cap's tilt is what the negative half measures, and the union
already bills that face as `drag_forward`. `liftbody_4m` measures −0.504 against its authored
+0.65, which is not a contradiction: 0.65 was solved as a pair (#1107), never off a mesh. Keep
the bias off the slope when reading it — the liftbody's α=0 normal force (−0.030) is #1369's
couple, not lift. Re-derive the table with
`python3 reports/aerodynamics-roadmap2026_12_02/findings/survey_lift_slope.py`; the refusal each
family carries because of it is in `BODY_LIFT_REFUSAL` in `utils/art/gen_parts.py` (#1383).

The same probe now prints the shape end as well (`shape lr`, as `ax × wide × thin` and `wide/thin`),
and `utils/aero_fineness.py` puts it beside the two bounds the repo already owns — the pair ceiling
`1.05 × 2√(cdS × cdF)` and slender-body theory's 2 per radian per maximum frontal area — and says
which one binds. Its verdict is why #1383's plan is not the cheap one it looked like: of the 9 defs
whose own mesh reads as lifting, **6 are GATE-bound** — the ceiling (`nose_cone` 0.772, `capsule`
1.111) sits BELOW the slope their mesh proves (1.576 and 1.505/1.268), so a derived `body_lift`
there would be set by the gate rather than by the derivation. The head-on `Newtonian Cd` column
saturates at exactly 2.000 for all 57 flat-fronted defs whatever their length, so it cannot supply
the drag half either; only its lift slope moves with fineness (the `fuel_tank` family runs
−1.865 at lr 0.22 to −0.983 at lr 2.50).

What was assumed rather than measured is the size of the prize, and `utils/aero_who_pays.py`
measures it: hammer one family's authored `drag_*` at a time (×20), difference what the sweep
reports, and the share is `pct / 1900`. It reports **both lines of action** the pass keeps —
`CdA` (the along-flow force) and `SideCdA` (the #947 crossflow normal force, `sideStripCdA =
4 hz (hy|dx| + hx|dy|)`, the one term in the shipped law where a part's LENGTH already enters
linearly) — because a family can be free on one and own the other.

```
                 axial CdA a0                        | crossflow SideCdA a+8
heavy_asp        decoupler 78.8  adapter 19.4        | fuel_tank 69.6  engine 27.8  (decoupler 0.4)
xr2              gear 33.6  nose_cone 28.4  rcs 20.6 | jet_tank 54.7  jet 21.7  capsule 16.7
tanker           fuel_tank 96.7                      | fuel_tank 54.2  engine 45.8
ranger           fuel_tank 92.0                      | fuel_tank 48.1  engine 47.2
heavy_two        fuel_tank 52.9  adapter 42.9        | fuel_tank 58.3  engine 35.4
central_radial   fuel_tank 64.2  capsule 35.4        | engine 56.8  fuel_tank 43.2
skiff_trim       capsule 28.5  wing 33.8 (surface)   | jet_tank 74.5  jet 25.5
```

*Second correction to the same paragraph, also 2026-12-03.* The crossflow column above was
mis-transcribed when this section was first written: `ranger 87.1` and `central_radial 69.7` are
those hulls' **axial** a+8 figures pasted into the side column, and the tanker row said "owns it"
instead of a number. Re-running `utils/aero_who_pays.py` on all seven beds (its verbatim output has
been in `reports/aerodynamics-roadmap2026_12_02/findings/09-who-pays-output.txt` the whole time, and
it was right) gives the numbers above. Two consequences, both of which the old table hid: the tank
families carry **43–75%** of the crossflow bill, not the "58–77%" the prose said, and they never
carry it alone — the `engine` family holds 22–47% of it on the stacked hulls and **owns**
`central_radial`'s outright at 56.8%. A crossflow retune that touched only tank cd would leave
more than a third of several hulls' side force where it was.

*Corrected the same day (2026-12-03): the first version of this paragraph was a four-ship artifact.*
What the measurement supports is that **who pays depends on which force is asked about and on the
arrangement**, not on the family:

- the fineness-**spanning** families (`fuel_tank` lr 0.22..2.50, `jet_tank` 0.50..2.50) own the
  head-on bill outright on most shipped hulls — tanker 96.7%, ranger 92.0%, central_radial 64.2%,
  heavy_two 52.9% — and 43–75% of the crossflow bill, always sharing it with the `engine` family.
  They are shadowed head-on only where an equal-radius `decoupler` heads each stage (`heavy_asp`) or
  they sit inside a fuselage (`xr2`);
- where they are shadowed, the pucks take over: `heavy_asp` head-on is decoupler 78.8% + adapter
  19.4%, and those pucks hold 0.4% of that stack's crossflow bill;
- the credit rule is depth, not width: each strip goes to the part with the greatest
  `depth = mount + max extent along the flow` covering it (`drag.h`, #945). "Shadowed behind the
  widest upwind ring" was a mechanism story the law does not tell.

So #1383's drag half is **not** second-order. On a tank-led hull most of the axial bill is one
family whose fineness varies eleven-fold and whose cd is a single constant. What survives of the
first reading is narrower: on a stack whose leading ring is a fixed-lr puck an lr law changes almost
nothing head-on, and the crossflow term already bills length geometrically, so an lr law applied
there must not charge the length twice. `decoupler` itself spans lr 0.12..5.00 across the catalogue
(`decoupler_radial` 5.00 against the pucks' 0.12, all four defs sharing one 1.10/0.90 pair), which is
why the tool now prints the hull's own lr range and the catalogue range side by side instead of a
spans/flat tag.

Three things the first version claimed that this measurement does not license:

- "the instrument checks itself": the hull rows summing to the `ALL hull defs` row pins that the
  axial bill is affine in the anchors (`partCd` blends convexly, the strip winner is geometric,
  `waveCd` is surface-only and zero below M 0.75). The partition is disjoint by construction, so no
  physics could ever trip that row;
- `fuel_link` billing 0.0 is not an authoring gap — it is the only hull def in the catalogue with
  **no mesh**, so the pass skips it (`hullVerts` empty) and no `drag_*` it was given could bill;
- the anchors are pre-multiplier: `decoupler` authors 1.10 fwd and the ship bills
  `1.10 × drag_cd 1.2 = 1.32`, which sits *above* the classic face-on disc figure — the #635 trap,
  standing in my own sentence about avoiding it.

Re-derive with `python3 utils/aero_who_pays.py [res/ships/X.json ...]`.

And the witness #1384 needs to argue about any of it now exists: `e2e/cases/flight/1384-hull-terminal-drop`
drops `tanker` nose-down with no canopy and pins the hull's own terminal velocity. Its division of
labour is deliberate — `|F|` settling to the weight, `v` falling while `rho` rises and `v²·rho` being
flat are true for any cd, while the LEVEL of `v²·rho` (8300..9000) is the catalogue's opinion.
Doubling `fuel_tank`'s anchors kills the level band and nothing else: `v²·rho` falls from 8538..8801
to 4416..4558, a factor 0.517 where a pure drag doubling predicts 0.500, and that 3.4% gap is this
hull's non-tank share rather than a tolerance to widen.

The angled half arrived the same day: `e2e/cases/flight/1384-tanker-broadside-fall` spawns the same
`tanker` with `pitch=-90` and `aoa=90` — hull horizontal, flight path straight down — and free-falls
it broadside. `SideCdA` peaks at **24.3 m²** while the union silhouette there is 32.4 m², `F/q`
reaches ~71 m² where the head-on case pins ~38 m², and the hull weathervanes through its own flow
and rings: ~7.2 s period, and in an 80 s probe an envelope of 59.9° → 11.6° over 68 s — ~16% of the
amplitude gone per cycle over ~9.5 cycles, a damping ratio near 0.027, with the per-cycle ratios
themselves running 0.85..0.93, so that is an average and not a fitted ζ. The strip bill is
24.3 = `drag_cd 1.2 × drag_side 1.1 × 18.4 m² of un-shadowed strip`: `refused` is in that product
(vehicle.cpp:5109-5123), and a strip and a silhouette are different numbers for the same box, so
"24.3 against 32.4" is not "75% of the silhouette is billed crossflow".

Mutating the fuel_tank family's `drag_side` ×0.5 kills the crossflow peak, the >6 m² angle-coupling
floor, the `partCd` blend band and the `F/q` level; ×2 kills the peak, the blend band and the level
but not the floor, which is what a floor does — only the downward direction can test it. Doubling
`drag_forward` leaves `SideCdA` at 24.34 while `F/q` climbs to 99.9 and the blended `Cd` to 1.32:
that invariance, not the blend band (which answers to both anchors), is what separates the two lines
of action. And halving the side cd lifts the fall speed from 102.7 to 110.5 m/s — that is what one
constant is worth on a hull that is not pointing anywhere. `utils/aero_mutate.py` runs this: it reads
a case's ARGS and CHECK lines off the case file and evaluates them with the runner's own parser, so
the table above is a command and not a claim.

Two things I got wrong on the way there, both worth keeping as warnings. First, I wrote that
"nothing in the suite yet witnesses the crossflow cd". False: `flight/947-a-hidden-body-normal-force`
pins the column at scale and its sign (`SideCp < 0`) on a flown ascent,
`flight/1211-held-alpha-polar-of-the-xr2` pins it in a ±3% band at a held +3.1°, and
`flight/1366-a-wind-tunnel-prints-a-polar-for-a-shipped-hull` pins it rising with sideslip. The gap
was a **large-angle, tank-led** bed — 947-a never gets past ~7° off its flow and its magnitude floor
sits at half its own peak, and 1211's 1.3 m² is a spaceplane at trim. (The broadside case now pins
`SideCp < 0` at large angle too — 15 rows, −0.93..−0.04 m — which 947-a only reached at ≤7°.)
Second, the first mutation pass came out entirely green because I edited the def named `fuel_tank`,
and this tanker is five `tank_r1.5h3`: `utils/aero_who_pays.py` groups by a def's `type`, so a
hand-written `--parts` mutant aimed at the wrong def changes nothing and says so by silence. Do not
read that as "a family always shares one set of anchors", though — the four families whose figures are
quoted above do at the subsonic level (11 `fuel_tank` at 1.00/1.10/1.00, 4 `decoupler` at
1.10/0.90/1.10, 6 `adapter` at 0.90/1.00/0.90, 2 `nose_cone` at 0.15/0.90/1.10), but catalogue-wide
one family does not: `capsule` is 0.35/0.80/1.30 on four defs and `capsule_cyl_r1h2` is 1.00/0.90/1.00,
and `capsule`, `jet` and `nose_cone` each diverge inside their own `*_sup` set. A "family" hammer
therefore multiplies different numbers inside those three, and the share it prints is still labelled
as one family's cd.

`--hull-lift-scale <0..3>` (#1378) is the difficulty opinion about that anchor: it multiplies
`def->body_lift` where the bill is struck, so the normal force and the `CLa`/`SM` contribution
it generates scale as the one law they are. It does NOT scale the drag anchors, so a part opted
in under #1107's fit is deliberately un-fitted while the dial is off-centre — that is the point
of a difficulty knob: `Ld` is allowed to change, the catalogue is not. Nor does it rewrite the
def: the catalogue stays the fact and the scale is the save's opinion about it. It is hull-only
because a dial that also scaled the lifting surfaces could not answer how much of a craft's
flight a hull is carrying, which is the question the pylon test asks. Two consequences worth
knowing before opting a family in: the hull's share of **rate damping** scales with it (the
same force read on each part's own sweep through the air, #1377), and on a hull that also
carries surfaces the **static margin moves** — one scalar on a subset of the slope terms shifts
the centre those terms weight, while a hull whose only slope is its own keeps its margin exactly
where it was. The merge is affine in the dial (`LiftSlopeSum::add`, and the scale is spent once at
`vehicle.cpp`'s `blift`), so the walk is predictable rather than a surprise, and the bench prints it
on every `make test`: `tests/test_aerosweep.cpp::test_hull_lift_dial_walks_the_margin_with_surfaces`
gives SM +1.666667 (0x) → +1.639477 (1x) → +1.613017 (2x) while CLa runs 62.334 → 63.193 → 64.052,
a hull share of 0.859 m²/rad. Its direction is the airframe's, not the dial's — that fixture's hull
lifts forward of the surfaces' centre, so turning the hull up pulls the margin down. At 0 the hull
lifts not at
all and the static pair dashes rather than quoting a centre of pressure for a hull that bills
nothing.

**The build pad prices hull lift with the flight pass's own chain** (#1108, landed 2026-12-03).
`buildStability` no longer walks `lift_area` alone: when any part opts in it runs `flowPlane`,
`projectPartHull`, `silhouetteBill`, `bodyLiftSlopePerQ` on the solved poses, with `--drag-cd` and
`--hull-lift-scale` passed in as parameters rather than assumed. Agreement is measured, not
asserted (`tests/test_stability.cpp::test_the_pad_prices_a_lifting_hull_like_flight`): on
`res/ships/two_hulls.json` at 8500 m, M 0.3 the pad answers CLa 1.544399550 / SM −0.183333333 and
the posed wind tunnel answers 1.54436296 / −0.183333333. The margin matches to nine digits; the
2.4e-5 slope gap is the **vertex source**, not a second law — the pad projects the corners the `.obj`
lists (the set `partGeomFingerprint` hashes) while flight projects Bullet's hull of assimp's float
copy, 1.9800001 against `A= 1.97995309` m². Two rules that pin came out of, both #945's:
**the union, never per-def areas** (mesh boxes sum to 3.00 m² and per-def projections to 2.4750
against the 1.97995309 the air bills, and both mutants read a *stable* airframe where the air says
−0.183 m), and **support along the flow is mount plus furthest corner**, never the mount station —
slide the 4 m hull 2 m aft and its mount falls behind the 2 m hull's while its nose still stands
forward, which is the difference between SM +0.038889 and −0.048611. The readout now says
`Aero: hulls 1 of 2 lift, CLa 1.5` because the split is a fact a builder cannot guess; the pad is
still blind to a seated suit (a Part in flight, one the partition can credit a strip to) and to
stowed gear (hidden in flight by `gearHidden`, projected here), and the rotation term of `depth`
has no pad witness — see the comment on `test_a_hull_reaching_upwind_keeps_the_strip`. Cost of the
machinery: 74 hull defs carry 5,374 distinct corners, ~126 KB resident. One number that is not a
bug but an argument for #1383's family gate: a hull turned 90° broadside with `body_lift` opted in
reads **CLa −6.864 m²/rad** — the model saying out loud that a sideways hull should not have opted in.

**Rate damping on a lifting arrangement is gated, and its pump band is measured but unentered.**
`dtauP/drate` (the wind tunnel's `--sweep-rate` axis, #1377) stays negative on every attitude
`res/ships/two_hulls.json` is swept at — −134.1 N·m per rad/s level, −27.2 broadside, weakening
monotonically — which is what `e2e/cases/flight/1380-b-…` holds; dropping `glm::cross(w, r)` from
`drag.h::localFlow` reddens exactly five of its checks — the `tauP` ordering, both
`dtauP/drate` bands, the monotonic-weakening check, and `SideCdA > 0` on the rate rows.
The hull kernel's OWN share of that slope turns
positive between 60° and 80° alpha (`sinα·cosα` inverts past its 45° peak and the law has no stall
shape): with 70 of 86 defs opted in at 0.65 the share runs −5.65e4 at α 0, −2.3e3 at 60°, +1.14e4
at 80°, against a net of −2.61e5 — damping by a factor of 23. The recipe for that catalogue is in
the case file, because a pump band nobody can re-derive is a band nobody can enter on purpose. A
lone hull books −0.0 at every attitude and every scale, so this brake — like the static margin
(#1380) — belongs to the arrangement and not to the def.

### Control budget: how authority is spelled

- Wheels are **rows**, one per drum (its axis, its rated N·m). `wheelRatingSum()` is a BUILD fact,
  never a budget (#648).
- RCS bells are their own rows, priced by their moment arm, solved **last** over rows **disjoint**
  from wheels/plates/TVC, reaching the hull as force at the pod — never `ApplyTorque`.
- Authority rows are `InlineVec` and rebuilt per substep: the law, not an optimisation target.
  `actuators.h` takes them as container templates so they cannot re-enter the heap (#645 must not
  undo that).

### Air columns

- Two families: one exponential (`sea_level_pressure` + `scale_height` + `composition`), or a
  `layers` table plus an authored `height`. A layer table **must** author `height` and **must not**
  author `scale_height`; `src/system.cpp` refuses either way, and a negative `scale_height` beside a
  table is a dead number, not "no scale height".
- Unknown atmosphere keys **refuse** (#721): `kAtmoKeys` names what is read, and a typo is reported
  with the body, the key path and the keys that ARE read.
- THE TRIO LOCK: `p0 = rho0 · g · H`, `a = sqrt(gamma · g · H)`, `T0 = g · H · M / R` — a property of
  the column, not of the spelling. The FILE authors `sea_level_pressure`; the loader resolves `rho0`
  from it, and on an exponential the gas **cancels** (#739). Direction matters: with `rho0` authored
  instead, warming the datum *raises* sea-level pressure, i.e. invents weight.
- `H == Rs·T/g` may NEVER be an assertion, ours or a source's (#685) — the number silently
  sacrificed is always `T`. Inside a level, `H_rho = T / (g/Rs + lapse)` (#686), so a table buys
  *shape*, never warm-and-thin. The column is weighed in geopotential depth (`g·R²/(R+z)²`) at
  `seaLevelRadius`.
- `rho/T/p/a` are FLAT at or below the datum and a hard ZERO at or above `height`. `top()` = authored
  height else 10·H. Not just air: `shellEdge = max(kMinShell, 1.2 × top)`, so a top moves the rot
  frame, the LowOrbit band, the HighOrbit cut, spawn beds and the atlas disc together — and a thin
  air is structurally free, because the 100 km floor swallows it.
- THE BAND (#682): a top is defensible only if a circular orbit just below it feels 10…1000 Pa of
  `q`. `utils/check_atmo_band.py` runs on `make test`; waivers are bound to a value, so moving a
  ceiling refutes the waiver by name. Caveat the gate does not print: its verdict is **inertial**
  `q`, while the aero path charges **air-relative** `q`, and on a fast rotator those differ a lot.
- Composition is authored by **mole** fraction; `molar_mass` and `gamma` are refused keys and
  resolved. The jet gate bills a **mass** fraction against the engine's rated intake, halves
  combining by min, and the mouth is `jet_intake_area` × how much of its own shadow the flow
  actually reaches (#1207).
- A PROPELLER (#1605) reads that gate's **density** share and no composition at all, which is the
  point: a sky with no oxidizer is a hole in a jet and a runway for this. `drag.h propeller()` has
  two ceilings — the blades, seeded by `jetIntakeGate(rho)`, and the watts the shaft can turn —
  and answers one `PropellerS` that feeds push, part card and bill. The bill is real:
  `Vehicle::applyPropellers` meters the ask against `powerTick`'s pre-disc surplus plus whatever
  the EC store can hand over in one step, and `powerTick` then bills exactly what that pass
  settled, so a dry pool stops the disc instead of running it on watts nobody paid for. The bound
  is per tick and on the disc's own share: a hull whose gensets are already short can ask the
  store for its deficit AND the disc in the same tick, and the unpaid remainder is dropped the way
  it has been for thruster hulls since before discs. `exhaust_scale` never touches a disc — it is
  nozzle expansion, the momentum of mass that LEAVES, and a disc throws none — at any of the three
  places thrust is quoted (armed push, `producedThrust`, `availableThrust`).
- THE DRAWN DISC (#1619) is not a law. `PropellerS` bills thrust, watts, air, wake and a bound and
  has no tachometer: an rpm would need a blade pitch the momentum model does not carry, and
  inventing one would be a rating nobody can check. So `drag.h propspin::` converts the shaft's
  *bill* into the rate `Vehicle::Draw` turns the mesh by — `demandFrac` is watts over the shaft
  rating, `rateTo` a first-order lag so closing the throttle coasts the blades instead of switching
  them off. Two numbers are choices and are stated as choices: 8 rev/s at full demand, and the 15
  rev/s strobe floor it stays under — a 2-blade disc repeats every half turn, so a 60 Hz frame
  aliases anything past that into a disc that looks like it runs backwards. The unit test pins that
  the floor IS that frame rate's Nyquist, because the e2e bed cannot see a wall clock. The angle
  integrates on the PAINTED frame (`Game::smoothingDt`), never the sim clock: warp buys more ticks
  per frame, and #1612 is what an animation that rides them looks like. No force, hull or save
  reads any of it, and `--prop-log`'s `swung=` is recovered from the model matrix so the bed cannot
  survive the rotation going missing.
- `air_follow` (#724) is one authored knob: the air nearest the ground follows the ground's
  temperature. Kerbin authors 0.35.

### Wind

`airRelativeVel = v_ship − (co-rotation + windAt)`, read in ONE call, in the equirect east/north
basis. A row is `{alt, east, north, up}`, m/s **relative to the ground** (the spin carries the
ground), optionally scoped to a lat/lon band (#767); `wind_gen: "rhines"` can expand anchors into
bands. Linear between rows, HELD past the last. It is **subtracted**.

The loader refuses: unknown keys; a band that does not rise on its own; bands that overlap at one
altitude; bands that leave a place unanswered or tie on area; `wind_gen` given a non-column row;
wind on a rim; `|east|` or `|north|` over 1000 m/s (raised from 500 because Neptune's own sheet says
0–580, #766) and `|up|` over 100; more than 64 rows; rows above `top()`. A **horizontal** row moves
Beta and never the spawn-line AoA canary; a row's `up` does move alpha. `Beta` itself is measured
against the pilot's right, not the hull's mirrored +X (#1225).

**What ships (#1546).** All six Kerbal airs expand their INVENTED `KSP_WIND` anchors with
`wind_gen: "rhines"`, the same spelling Uranus/Neptune use. The v1 refusal ("Ro 0.1–0.6, where the
cascade argument is weakest") had it backwards: that is the jet-forming regime — Earth's own
40 m/s column gives Ro 0.043 — and the generator only refuses above Ro ≈ 2.1. Belt counts from
each body's own spin: Kerbin/Shay 4 belts per hemisphere (9 bands, 18 rows), Jool/Duna 3 (7 bands),
Laythe 2 (5), Eve 1 (3). The equatorial belt keeps amplitude 1, so the fastest wind and every
q/Mach figure are the anchors' own; the equatorial pads keep their column, while a pad at
29.4°N would sit in the first westward belt (×0.1^¼, −2.81 m/s). Since #1655 none does:
`north_pad` and `north_airstrip` live at 46.4°N, in the second belt (×0.1^½ — measured
+1.595 m/s east, wind_north 0.0, by e2e 1225-a), and `polar_pad` reads ×0.1. The Surface
Map's `kMinArrowRings` is 10, so Kerbin's 9 bands draw the
uniform grid — whose arrows still sample the belts, direction alternating — not one ring per
band. The live expansion is pinned in `test_scenarios` (row counts, equatorial amplitude, the
first westward belt's sign and 0.1^¼ decay); e2e flies the frozen e2e world, which keeps the
pre-#1546 columns. One sensitivity worth knowing: the flying-cruise bed spawns at 11.1°N, inside
the equatorial belt for the current seed (its edge sits at 14.4°) but within the jitter's reach
(edges may land 7.9–14.6°) — a re-seed or spin tuning can move that bed into the westward belt.

**Earth is authored, not generated (#1547).** The real-world catalogue's Earth used to ship a flat
5→40 m/s eastward column — eastward over the equator too, where the trade winds actually blow
*west*. `wind_gen` cannot fix that: its equatorial belt is eastward (amplitude 1, anchor sign), the
opposite of Earth's trades. So Earth authors its three-cell surface circulation as five gap-free
latitude bands (7 rows), ground-relative, +east = spin sense:

- `[−30, 30)` trades: −5 m/s (westward), held aloft
- `[30, 60)` and `[−60, −30)` westerlies: +10 m/s at the datum, +40 m/s at 11 km (the jet core,
  now confined to mid-latitudes), held above
- `[60, 90]` and `[−90, −60)` polar easterlies: −5 m/s (westward), held aloft

Speeds are the standard three-cell surface climatology (NOAA/NWS JetStream "Global Circulations";
Ahrens, *Meteorology Today*); the 40 m/s jet keeps the figure #688 already justified as a mid-latitude
core, not earthfact.html's 100 m/s storm extreme. Every figure stays under that sheet's "0 to 100 m/s"
ceiling, so `check_fact_wind` passes without a numeric waiver — the band structure is comment-level
climatology, the pattern the file already uses for Venus's cloud-top and Titan's table. The live
equator now reads −5 m/s west (the `flying-trim` lat=0 spawn), lat 45° reads the interpolated jet
(+33 m/s at 8.5 km), the poles −5 west; pinned in `test_scenarios`. e2e (`flight/688-earth`,
`render/717`) flies the frozen world's pre-#1547 column. Jupiter/Saturn (sheet-authored bands),
Venus/Titan (superrotation columns) and Uranus/Neptune (`wind_gen`) are unchanged.

### Readouts

Off a **direction** → dash. Summed off **forces** or solved from the **body** → print. A **magnitude
of the flow** → print. Absence means *no source* and reads as a dash, and an absence needs its own
spelling no authored value can collide with (#726) — never a plausible 0. Cadence and readout state
live on the object that OWNS the window, not in a static in the drawing loop, and a rails reset
takes a readout's value, peak and gate together.

The physics readout lives in **Game Debug** (F1), under its own `Aero` heading, since 2026-12-04; it
used to be the text under Telemetry's plot grid, and Telemetry is four plots again. The move follows
the line that window already drew for steering (#646, #649): the pilot-facing verdict stays in the
player windows — AoA in Surface Info, the forces as F4 arrows — and the per-channel anatomy that
answers "why" sits behind F1 beside `--drag-log`'s own figures. It shows both halves of every family
it carries a row for: the signed **station** (`SideCp`/`BodyCp`/`FormCp`, metres ahead of the COM) and
that family's **lever** (`SideArm`/`BodyArm`/`FormArm`, |torque| over its own force) — the pair
`--drag-log` has printed since #1373/#1387, which the panel quoted only half of until #1388. The
hull's axial pair (`CpL`/`CpLArm`) has no row there at all, and that omission is deliberate: the rows
are the families a pilot can trim, and the axial hull bill is one you read off the log. A cell's sign
means direction, not magnitude: `zsign()` drops the minus from anything that rounds away inside the
row's own display step, so `Beta: -0.00` cannot claim a sideslip nobody can see (#1393), and the
`(restoring)`/`(diverging)`/`(neutral)` word beside `SM` and `FormCp` is chosen from that same snapped
value — the word always describes what the number displays. The block
draws through `uiText`, not `ImGui::Text`, so `--ui-list` reads exactly what the pilot reads (#601's
channel) and `flight/1388-a` can pin panel against row. That is also how #1388 found that 10 of the
block's 11 rows were being laid out below the window's plot grid and never painted at all.

---

## 2 · Decisions, with reasons (revocable)

- **Kerbin is Earth-like** (#686/#690, 2026-11): `sea_level_pressure` 101325 Pa, datum 288.15 K, a
  seven-level US76-shaped table ending near 80.5 km, `height` 85 km, N2/O2/Ar/CO2 by mole fraction;
  `rho0` is a resolved consequence (≈1.225), not an authored number. Shay and Laythe ride the same
  table. What the decision was really about is the *datum* — one anchor the whole atmosphere ladder
  could be argued from — not the figures.
- **The blunt body's regime is measured, not multiplied** (#635, 2026-11-26). The shape of the
  transonic join is knowingly wrong (ramp, where a real body steps, #1210): a wrong shape that can
  be measured beats an unfalsifiable one.
- **No VAB gating for new airplane parts.** The player is not told what is aerodynamically wise.
- **Rails refuse the air** (`Vehicle::canRail`, `game.cpp`): a rails ship is vacuum by construction,
  so an aero load needs no fudge at warp. Rails do NOT refuse the ENGINE, so an engine's number has
  to behave at warp. #340 (a rails tick stepping clean over an atmosphere at high warp) gates any
  reentry work.
- **The game has no failure mechanic** — `PartDef` has no thermal or structural fields, and the only
  part that ever leaves a ship is a decoupler the player pressed. So heat would be the game's FIRST
  way to lose something, which is why readouts come before damage (#553 stays open).
- **Heat fairness**: heat may only end a mission at a moment the PLAYER authored — the interface
  aimed at, the throttle held, the parts mounted — never silently through a coast they did not
  choose. No hidden red bar.
- **Authoring licence**: not a replica, not a climate model. Inventing a value is fine **when it is
  written down with its analogy and its consequence**. Reusing a published row that contradicts our
  own light is not inventing — it is inheriting someone else's inconsistency.
- **Climate, humidity, rain, clouds-as-physics**: disclaimed, out loud, forever. Our "climate" is an
  authored surface field plus a steady diurnal/seasonal response, tuned to look right, and we say so.

---

## 3 · Habits that generalize

Mined from the aero/atmosphere campaign. None of this is about air; it is what verifying anything
here looks like.

- **Can this readout ever be non-zero? Which mutation makes this test red?** If either answer is no,
  it is not a readout and not a test. Delete it.
- **A readout also has to be PAINTED, not merely drawn.** A registered row that lands outside its
  window's client rect is invisible, and `--ui-list` says so with `clipped` — but only for rows drawn
  through `uiText`. The Telemetry aero block spent a season ten of eleven rows deep in that state:
  its 2x2 plot grid positions cells with `SetCursorPos`, and everything drawn after the grid inherited
  that cursor and fell off the window (#1388, `flight/1388-b`).
  Two axes get measured, not assumed. **Viewport:** a content-fit window has no height of its
  own, so where its rows fall is left to imgui's position clamp, and once the content is well past
  the viewport there is no scroll range at all and the overflow is gone for good (#116's one-way
  door). For a *small* overflow content-fit still scrolls — measured 5 aero rows clipped before the
  wheel and 0 after at 600 — so a fold bed witnesses reachability, not boundedness (#1391).
  **DPI:** a geometry pin has to be a multiple of the row height, not pixels; a `< 260px` span
  bound reddened a healthy window at `ui_scale 1.4`. And a third, still open: a row **wider** than
  its frame is drawn cut off with no `clipped` tag at all, so the audit reads it as fine.
- **Mutate one file at a time.** Two guards firing at once tells you nothing about either. A
  mutation that trips a *different* guard proves nothing about the pin you meant: write the mutation
  to remove the whole fact, not one field of it.
- **Assert exactly, not "enough."** `len(rows) >= 8` over ten pages lets two stop parsing and moves
  the median that converts nineteen values. Guard the count AND the type at the one place the value
  is known for what it is.
- **Never default an authored quantity.** An unpriced knob defaulting to 1.0 printed a plausible
  number beside a dash. A dash is the honest column. Ask what the DEFAULT prints when no source
  answered.
- **An assert is not a guard when the data can reach it legally.** Compose the law in one function
  that answers the safe value instead of trusting every caller to test first.
- **A log column is measured or recomputed, never both** — and if recomputed, at the same instant the
  model used. Printing a value the print step had already rounded turned a 0.05 K band into a 0.01 K
  one.
- **Prose that ties two numbers together is a claim a mutation test will never redden.** Verify it
  arithmetically before writing it. (This file carried one for a day: a rule about the loader
  silently defaulting atmosphere keys, true in 2026-11 and false today, copied in without checking.)
- **Signs are settled by doctoring the data and watching several runs disagree**, never by reading the
  code and nodding.
- **Pin the shape of input the real caller hands over**, not the ideal one. Every test input was unit
  length while production passed a raw offset, so deleting the normalisation passed 61 checks.
- **A provenance string has to compose, not append.** Where a chain exists, every link has to ride or
  the marker is decoration.
- **A coverage push prices away your dash subjects.** Before filling the last hole in a data file,
  find the cases that pin a dash and choose their replacements first.
- **A CHECK line is python: count its parens before running the game.** A case that will not parse
  fails in 0.0 s, which is easy to mistake for the harness.
- **Copy a file aside to mutation-test it.** Restoring from git resets to HEAD and eats the
  work-in-progress.

---

## 4 · Re-derive, do not quote

The scenarios test's Kerbin density literal (0.3435085 kg/m3 at 12 km over a 12 km sea) is
`utils/atmo_profile.py`'s quadrature, sharing no code with atmo.h. It moved twice, both times the
CHECK getting closer to the truth: #739, +1.4e-6, because the file authors US76's own 101,325 Pa
rather than the rounded 1.225 kg/m3; #708, -1.2e-5, because the field the column is weighed in
stopped being an authored 9.81 and became the 9.81078 Kerbin's own mass and radius give. The test
reddens if the column is weighed at the MEAN radius instead of the field at the sphere the air
starts on (#697) -- the datum sits 12 km out, so the field there is (600/612)^2 weaker and the
column multiplies it: 52 % at the 85 km top.

`utils/atmo_profile.py`, `utils/check_atmo_band.py` (runs on `make test`),
`utils/make_solar_system.py --check`, `utils/gen_systems.py --check`,
`utils/art/gen_parts.py --check --strict`, `make aero-faceprobe`, and `./osp` with `--info-log`,
`--solar-log`, `--atlas-dump MS`, `--ascent-log`, `--drag-log`, `--force-log`. The rule this whole
file exists to enforce: a number without the tool that re-derives it is a number waiting to be
quoted wrong.

`--force-log` has two kinds of row and they are not interchangeable (#1353): a force row names
the def that billed — or `(bodies_union)`, because the hull's axial force is billed once, at the
cp, and never split — and a `no bill of its own` row names the route that left a part out, with
its `cdA=` share of that unsplit union bill beside it. Reading only the first kind under-counts
the front of any hull: `nose_cone_r1h3` carries **2.45 m²** on the shipped spaceplane and 0.5 m²
on `xr2` with no row of its own, because the crossflow law charges a hull part only for the strip
of its shadow the union HID (#947). Re-derive both with
`./osp --startship xr2,res/ships/xr2.json,Kerbin,flying-cruise --force-log --timeout 6 --no-paint --sim-press 3000,0,G`,
which also shows the latch case: 45 force rows + 1 no-row row geared, 42 + 4 with the gear
stowed, and all 15 defs accounted for either way.

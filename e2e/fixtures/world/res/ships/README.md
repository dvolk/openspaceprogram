# The shipped airframes: what they are FOR

Every aero case used to be re-baselined after every law change, which means the suite
was pinning incidents instead of a design. This file is the design. A law change is
judged against these numbers, not against last week's. History: `git log`, tickets.

The aero beds start in the air (`flying-cruise` / `flying-slow`, `--sim-steps`), so they
carry no takeoff constraint: no wheels, no thrust-to-weight floor. Ground starts are a
separate route now -- a `RUNWAY` site stands a hull horizontal on its gear
(`skiff_gear.json`, `site=ksc_runway`, e2e `flight/850..853`); see "Landing gear" below.

## The ship: skiff (the template)

| | |
| --- | --- |
| analogue | light utility plane (Cessna 152 class) |
| hull | `capsule_r0.5h1.5` at the root, `jet_tank_r0.4h2` stacked 1.75 m aft of it, engine 3.25 m aft |
| mass | 569 kg (472 kg of parts with the tank full + one 97 kg kerbal; the pod seats one) |
| wing | 24.0 m2 authored, span 16 m, AR 10.7, bolted to the TANK, 1.2 m aft of the pod's centre |
| as the model groups it | one 25.1 m2 system at AR 10.19 (the two wings plus the ailerons hung on their trailing edge), one 5.1 m2 tail system at AR 3.12, fin (1.4 m2, AR 1.40) and rudder (0.48 m2, AR 3.00) each their own (`OSPAEROSYS=1`, #556/#570) |
| loading | 23.7 kg/m2 |
| cruise | 40..42 m/s at 6.4..7.7 km once the phugoid damps (#585), +4.9 deg of angle of attack -- 47..50 m/s at 5.5..6.1 km in the pre-#686 air |
| glide | sinks 5.4..5.8 m/s unpowered at that speed (6.5 m/s in the old air; sink goes as 1/sqrt(rho) too) |
| L/D | **8.1, measured off the log** -- `--drag-log`'s `Ld=` column reads 8.07..8.13 in every settled window at AoA 4.7..4.8 deg (`e2e/aoa_polar.py --ship res/ships/skiff_trim.json`, 2026_11_27). The 8.6 in this row and the 8.64 in the comparison table below came from a wing-only analysis pass, so they sit ABOVE the whole-airframe figure rather than beside it; #694 asked for a log number and that is it. Target >= 10 either way; the lever left is the hull bill -- #558, and #1237 for the part that grows with angle -- span is banked, #567 |
| static margin | +0.55 m |
| roll | aileron pair on the wing, `roll` axis (563-roll-ailerons), and the pod's 100 N m wheel. 0.24 rad/s at full stick and 29-31 deg of bank: the span #567 bought cost roll authority (#588) |
| stall (7 km) | 17.7 m/s (23.1 m/s in the pre-#686 air, which is the row #567/#543 quoted) |
| bill at cruise | body `Cd 0.385 x 0.82 m2`, charged 0.38 m2 by the `--drag-cd` 1.2 the force applies; wing profile 0.60 m2; induced 0.33 m2. The 0.59 this row carried since 2026_11_07 is the PRE-#945 area-weighted mean -- the design audit still prints it as `cd 0.383 (was 0.584)`: under the upwind-most partition the pod owns 0.78 of the 0.81 m2 union and the tank behind it is `visA 0.04` |

Those are `skiff_trim.json`'s numbers (`skiff.json` plus `"trim": 12` on both elevators
and nothing else), measured 2026_11_07 on `flying-cruise` with `--drag-log` and no
stick, `--sim-steps 4000 --time-accel 6` (396 s of flight): once the phugoid damps --
`t > 150 s` -- it holds AoA 4.9 deg at 40..42 m/s, sinks 5.4..5.8 m/s and bills 0.82 m2
of body plus 0.61 m2 of wing profile and 0.34 m2 of induced in every row. A glide bed
always has an altitude in its answer, because it is sinking: those rows are 6.4..7.7 km,
and the same hull reads slower still the lower it gets (#585 is why it has not settled
yet). The row that did NOT move is L/D: 8.64 is a property of the airframe at 4.9 deg,
and #686 changed the air, not the hull. Measured again on 2026_11_27 through
`e2e/aoa_polar.py` (trim 12 on the elevators and no key input at all -- the authored trim is
what holds the angle; a `--sim-press START,0,X` does nothing, see that tool's header, 400 s): the
angle holds 4.70..4.80 deg, `--drag-log`'s `Ld=` reads **8.07..8.13** in every window past
t = 60 s, and the bill is 0.38 + 0.60 + 0.33 m2. So the log CAN print the ratio -- #694's
`Ld=` column is lift over the drag the air applies ALONG the flow, which is the ratio a
glide ratio is meant to match -- and what it prints is 8.1, not 8.64; the hull bill is
what puts a whole-airframe figure under a wing-only one. The ratio these rows used to
imply, speed over sink, is not a reading of it at all: across those settled windows the
speed swings 39.8..55.5 m/s against a sink that stays 5.2..5.35 m/s, so v/sink runs
7.6..10.4 window to window while `Ld` holds 8.1. That is #585's phugoid still alive in the
speed variable, not the airframe.
The same command measured 47..50 m/s / 6.5 m/s / 5.5..6.1 km on 2026_11_02, in the air
Kerbin wore then (one 5500 m scale height, rho 0.346 at 7 km). Both sets are in this file
because a law change is judged against the design, and #686 was a world change: the
speed and the sink moved by about 1/sqrt(rho) -- 0.346 -> 0.502 kg/m3 at the bed, which
is a factor of 0.83 -- and the angle of attack, the trim, the bill and the margin did
not move at all. That is the check this file is for.
The pinned case (`flight/492-elevator-trim`: 50 s at `--time-accel 1`, throttle opened at
t=25 s) is the same hold caught before it damps: AoA 3.9..4.7 deg, speed swinging
30..96 m/s against 8.5 km of height -- #682's taller sky put the bed there, and #693 is
open on the bed spawning 1.9x this hull's trim rather than the 1.6x it was written for.
`skiff.json` itself -- no trim -- flies this hull's zero-moment AoA of +2.5 deg: 50..64
m/s sinking 10-12 m/s in the old air, and only
L/D 5.3, because at that speed the body bill and not the wing pays the drag. So the
12 deg of tab is not only a pitch offset, it is the difference between this hull's worst
and best glide.
#570 then hung the control surfaces off the trailing edges they hinge on instead of
burying them 0.4-0.5 m inside those surfaces: worth +0.04 of L/D and -0.07 m/s of sink,
which is not why it was worth doing -- a plate inside another plate is a thing the
player can see and the law has no word for. Span has been bought since (#567, the third
row of the table below): what this airframe still leaves open is the hull bill (#558)
and the roll authority that span spent (#588). The tailplane pair stands 1.65 m behind
the wing where the spindle's stood 0.85 m, so the same 12 deg buys roughly twice the
pitch authority -- which is why this hull sits 2 deg nose-high at the same setting.

The stall row is arithmetic off the same law, not a flight measurement: 5.45 kN of
weight at 7 km (569 kg x 9.81 x (600/607)^2) against the airframe's 168.0 m2/rad of lift
slope at the shipped wing's 20.1 deg stall angle, in 7 km air -- which since #686 means
rho 0.594 rather than the 0.346 the same height wore in the isothermal column, so the
answer is 17.7 m/s where that expression used to print 23.1. The 24 m/s
this row carried until #567 is the same expression with 559 kg and 153.6 m2/rad in it.

**What the swap and then the wing cost, measured on three hulls** (same `--drag-log`,
each with `"trim": 12` on its elevators, read only in a matched 5.0..5.5 km band once its
phugoid is damping -- a glide bed sinks, so comparing two hulls at the same TIME compares
them in different air; `git show 34ae422:res/ships/skiff.json` is the middle row's hull
and `34ae422^:res/ships/skiff.json` the spindle the swap went back from, #568):

| hull | mass | AoA | glide speed | sink | L/D | SM | body bill Cd x A |
| --- | --- | --- | --- | --- | --- | --- | --- |
| one `fuselage_r0.5h3.5` spindle | 633 kg | +3.1 | 64..70 m/s | 10.4 m/s | 7.91 | +0.73 | 0.11 x 0.87 = 0.10 m2 |
| pod on a `jet_tank_r0.4h2`, 12 x 1.8 m wing | 559 kg | +5.1 | 46..48 m/s | 7.3 m/s | 7.53 | +0.58 | 0.48 m2 |
| same hull, 16 x 1.5 m wing (#567, shipped) | 569 kg | +4.9 | 45..47 m/s | 6.2 m/s | 8.64 | +0.55 | 0.48 m2 |

This L/D column is `|L|` over the drag bills the aero pass prints, NOT glide speed over
sink, and the two only agree when the row IS a settled glide and the bills are charged what
the force applies: the shipped row's own speed and sink say 7.4, its column says 8.64. Two
things were between them, both now measured -- `--drag-cd` 1.2 is missing from the column's
`Cd x A` (6 %), and #699 found the bigger half: the lift sum left a control surface's
deflection force out, which on a hull trimmed by a 12 deg tab is 13 % of the force holding
it up. Since that fix the same recipe re-derives to 7.66 raw, 7.17 charged. The rows are
left as they were measured so the sweep still compares like with like. Which ratio gets
re-measured into this column is settled now (#694): `--drag-log`'s `Ld=` column is lift
over the drag the air applies ALONG the flow -- the ratio a glide ratio is meant to match
-- and on the shipped hull it reads 8.07..8.13 in every settled window at AoA 4.7..4.8 deg,
against the 8.64 this table carries from the old analysis recipe.

The last two rows are the sweep on #567 -- one 660 s bed each, the same altitude band --
so their difference is the wing and nothing else, except that the middle row still has
#570's buried control surfaces in it (worth 0.04 of L/D and a few mm of margin). Netting
that out, #567's wing alone bought +1.1 of L/D and 1.0 m/s of sink. The spindle row is as
it was measured for the swap, on that swap's bed, and is here for the silhouette
comparison below rather than for a sink comparison.

Both hulls bill the same 0.48 m2 of body (`Cd` 0.59 on a 0.82 m2 union); the sink rows
above read 5.0..5.5 km, which is why they are 0.3 m/s kinder than the design row at the
top of this file -- though note the vintage: that table is a matched-band comparison
measured in the pre-#686 air and has not been re-run since Kerbin changed, and the design
row above it now reads 6.4..7.7 km. Comparing a #567-era sink row against a #686 one is
comparing two airs, which is the trap this file keeps warning about.

All of that gap is coefficient, not shape: the two hulls present almost the same
silhouette (0.82 vs 0.87 m2) and differ fivefold in what it is charged. Nose-on, the
spindle's authored `drag_forward` 0.1 bills a union Cd of 0.11, while the stack's
capsule 0.35, tank 1.0 and engine 0.15 area-weight to 0.59. The tank's 1.0 is a flat
end charged as a flat plate, which is what #558 is about (2 m long on a 0.8 m diameter
is not a flat plate); #514/#491 own the union area and the force point per part. This is
NOT a reason to author a lower Cd: the stack is what a player builds, so the number it
pays is the honest baseline. What it buys: a cockpit with a seat, 2000 Wh of charge,
propellant in
a part that is not also the crew compartment (staging the old `fuselage_r*` away threw
the crew out with the fuel), the pod's 100 N m reaction wheel -- fuselage parts carried
no `torque`, so the spindle had no wheel at all -- and 74 kg less to carry, which is why
the heavier-looking hull sinks 3 m/s SLOWER in the same air. The spindle is since
deleted (#1211); the two rows it bought are kept below as measured history.

The jet and the glider were deleted (2026_11_01): they were rockets with wings bolted
on, and their envelope cases cost more to keep than they were worth. A new airframe
should be built from this recipe and get its own row here.

## Posed polars: each shipped airframe's design point, measured without flying it (#1375)

`--aero-sweep` (#1366) poses one shipped hull and moves the air through it -- one
`applyAeroForce()` per (Mach, beta, alpha) point, no harness, no phugoid wait, about two
seconds:

```
osp --startship skiff_trim,res/ships/skiff_trim.json,Kerbin,flying-cruise \
    --aero-sweep --sweep-alt=7000 --sweep-mach=0.129 \
    --sweep-alpha=-4,0,2,4,4.76,4.8,6,8,10,14 --sweep-out skiff.csv
```

The design point of an airframe is where its own authored trim puts it: the angle at
which the pitch moment (`tauP`) is zero, which is the angle it holds with no stick. That
angle is a bracket, not a reading -- the grid carries the two rows that straddle the
sign change. Measured 2026_12_03, posed level, plates at their authored trim:

| airframe | posed at | zero-moment angle | L/D there | bill: hull form + profile + induced | SM |
| --- | --- | --- | --- | --- | --- |
| `skiff_trim` | 7000 m, 40.8 m/s (M 0.129) | **+4.76 deg** | **8.15** | 0.373 + 0.601 + 0.328 = 1.320 m2 | +0.552 |
| `skiff` (no trim) | 7000 m, 40.8 m/s | +2.45 deg | 5.96 | 0.328 + 0.452 + 0.096 = 0.876 m2 | +0.553 |
| `xr2` | 8500 m, 139.7 m/s (M 0.45) | **+3.02 deg** | **2.08** | 2.543 + 0.395 + 0.472 = 3.410 m2 | +0.678 |
| `xr2` | 8500 m, 93.1 m/s (M 0.3) | +2.98 deg | 1.98 | 2.531 + 0.393 + 0.408 = 3.332 m2 | +0.678 |
| `heavy_asp` | 8500 m, 93.1 m/s (M 0.3) | 0 (symmetric) | 0 (peak 0.76 at +20) | 70.612 + 0 + 0 = 70.612 m2 | none -- the column dashes |
| `liftbody` | 8500 m, 93.1 m/s (M 0.3) | **none -- `tauP` > 0 at every asked α** | 1.02 at ±20 | 0.238 + 0 + 0 = 0.238 m2 (at α 0, on A 1.98) | ±0.0033 at ±20, flipping sign with α |

The brackets, so the angles above are not assertions: `skiff_trim` reads tauP -0.98 N m
at +4.76 and +32.48 N m at +4.80; `skiff` reads -3.09 at +2.45 and +38.92 at +2.50; the
XR-2 reads -181.6 at +3.00 and +20.6 at +3.02 in the fast slice, -75.6 at +2.96 and +9.3
at +2.98 in the slow one. **The design angle moves with speed**: compressibility raises
this airframe's whole lift slope by 6.8% from M 0.3 to M 0.45 while the trim's lever does
not follow it, so the same authored trim lands the hull a couple of hundredths later at
the faster speed. Nothing in the fleet records said that until the tunnel had to bracket
both.

`liftbody` is in this table because it is shipped content (#1097, in two sizes since
#1231) and this file is the design record, not the flyable list. Its row is #1369 in one
line: there is no zero-moment angle to bracket, because `tauP` is positive at every asked
α in −30..+50 and **even** in α (+32.76 N m at both −30 and +30, +1.83 at 0) -- a couple
that does not change sign with attitude is not a spring, whatever its size. Its static
margin is ±0.0033 m at ±20 deg and flips sign with α, so any positive α is already
diverging; and `CpL` equals `FormCp` to the last digit on every row, so the column a
player would read for the lifting centre is quoting the form-drag centre (#1373). Its best
glide, L/D 1.02 at ±20 deg, is the #1107 pair's solved 1.03 arriving from an independent
direction -- the fit is good, the trim is what is missing. Hands-off it turns itself over
in ~50 s, which `flight/1097-a` pins as shipped behaviour. Four candidate sections (chine on
the mid-plane, the reference moved onto the section's own centroid, a boat tail) are measured
on #1369 with their meshes written out: centring the chines zeroes the couple for free but
leaves the hull neutral, and the one section that gets a real spring has nothing to damp it
with (ζ ≈ 0.001, flown through ±130 deg). This row is not a fix proposal -- it is the reason
#1369 is a mechanism question and not a shape question.

`res/ships/two_hulls.json` is NOT a design row and has no place in the table above: it is
`testship`-hidden and exists so #1380 has an arrangement to ask -- `liftbody_4m` with
`liftbody_2m` bolted below, 196 kg, SM −0.183333 m at level flight, held red by
`flight/1380-a` and green-gated by `flight/1380-b` for net damping. If its numbers ever
look like a design row, the mistake is in the geometry, not the file.

The bill column is the three terms the law computes, and on three of these hulls they add
up to the ship-wide `CdA=` exactly -- to below the printed precision on all 18 skiff rows
and all 5 asparagus rows. On the XR-2 they do not: 0.044 m2, 1.3% of its bill (4.6% at
-4 deg), has no column, which is #1376. Its `CdA=` at the design row is 3.523 m2 rather
than the 3.410 the terms sum to. So "the hull is `CdA` minus the surface bills" is not a
hull figure on every airframe -- on the XR-2 it reads 2.656 m2, 4.4% above the hull-form
term -- and that is why this table and the cases quote the term.

Four of those numbers reproduce what this file and the flight cases measured the hard
way, and that agreement is why the posed pass is worth pinning:

- the skiff rows above: the cruise row's held AoA 4.70..4.80, `Ld=` 8.07..8.13, bill
  0.38 + 0.60 + 0.33 m2 and static margin +0.55 m all come out of a posed row at
  +4.76 deg (angle from `tauP` crossing zero, not from flying);
- `skiff.json` with no trim: this file says it flies the hull's zero-moment AoA of
  +2.5 deg. The tunnel brackets it at +2.45 deg, and the L/D there is 5.96 -- against the
  5.3 this row carried, which was measured in the pre-#686 air at 50..64 m/s, so the
  angle matches and the ratio is a different sky.
- `xr2`: e2e `flight/1211-held-alpha-polar-of-the-xr2` flies it and reads AoA 3.1,
  Cd 0.444 on A 4.79 m2, Profile 0.40, Induced 0.50, L/D 2.06..2.16, SM 0.68. The posed
  design row reads 3.02 / 0.4426 / 4.787 / 0.3947 / 0.4725 / 2.0796 / 0.6779.

What the authored trim costs, measured on the same 13 parts at the same pose: the bare
hull's best glide in this grid is L/D 10.03 at +6 deg, which meets this file's
"Target >= 10"; with `"trim": 12` on both elevators the best in the same grid is 8.60 at
+6 deg. Trim buys hands-off cruise at +4.76 deg and spends 14% of the ratio to do it.
Whether that is the right trade is a design question; the number is now in one place.

Posed is not flown. The flown rows come from a hull that is sinking, pitched by a phugoid
#585 says has not damped, in air that changes with height; the tunnel poses one attitude
in still air at one altitude. That four independent quantities land within about 1% at
once is the evidence the pose is a fair stand-in, not a proof.

Three e2e cases pin this: `flight/1375-a` (skiff_trim's design point, plus the curve --
lift rising, drag minimum at +2, L/D turning over inside the grid at +6, a 9.0 ceiling
that records the doc's "Target >= 10" as not-yet-met for the trimmed hull),
`flight/1375-b` (xr2 at two Mach numbers: the crossing bracketed in each slice, the design
row's Cd / A / Profile / Induced / hull-form / SM pinned against flight/1211, and the
slices paired against each other -- `CLa` by exactly the Prandtl-Glauert factor
1.06820683, `Induced` by its square, `SM`, `A` and `Cd` not moving at all) and
`flight/1375-c` (the negative control: `heavy_asp` declares no lifting or steering surface
at all, so both surface bills and the lift slope must be exactly zero on every row, the
static margin column must dash, lift at zero alpha must be exactly 0.0, the -6 and +6 rows
must mirror each other to the last digit, and L/D must never reach 1).
The last one is the check that keeps the other two honest -- the law must not invent lift
where the hull declares none.

## The recipe for a new airframe (measured, so it is mechanical)

1. **Body: a nose cone on a pod on a tank.** `nose_cone_r1h2`/`r1h3` in front (the
   slender family is what a nose actually is: `nose_cap`'s h/r 0.50 mesh measures Cd
   1.597 nose-on, a wall with a dimple, against 0.397 at h/r 2 and 0.198 at h/r 3 --
   #1211), `capsule_r0.5h1.5` or `capsule_cyl_r1h2` behind it (crew, charge, a 100 N m
   wheel) with a `jet_tank_r*` stacked on that -- `attach: "down"`, so the tank's top
   node mates the pod's bottom one -- and the engine at the back of the tank. That is
   the shape a player builds and the shape every other window reads: crew, charge,
   propellant and staging all live on pods and tanks. The one-part smooth spindle
   (`fuselage_r*`, Cd 0.10 nose-first, crew, declared dry mass, half its bounding
   volume as jet fuel) is deleted (#1211): it was cheaper than this stack, carried a
   seat AND the fuel AND no wheel, and above the band its own mesh billed 0.374
   anyway, so the 0.10 bought nothing a player could keep. A body MAY be several
   parts: same-cd parts average in the area-weighted mean, and the silhouette unions,
   so a stack bills correctly -- it just bills more. Segments are a content job (see
   the ticket), not a law one.
2. **Wing station is a design input**, and the wings go on the TANK -- a wing belongs to
   what it is bolted through (#565), and that is where the ailerons get their
   trailing-edge nodes (#566). The old barrel stacks put the wing behind the centre of
   mass by accident; a one-piece body put it 0.7 m ahead and the airframe tumbled
   inside a second. On the skiff, tank-local `z: +0.55` puts the wing 1.2 m aft of the
   pod's centre and the COM 0.32 m ahead of the wing: SM +0.55 m.
   **Span is the lever on the induced bill; chord only buys lift.** `drag.h::inducedCd`
   charges a lifting system `(cl x A)^2 / (pi x 0.8 x span^2)`, so the only shape term is
   the span squared -- the bill is for the LIFT, and span is how you buy it cheap. Chord
   buys lift too (less AoA for the same weight, hence a lower stall floor) but pays
   profile drag and mass, and it moves the bill only by changing the speed and trim the
   hull settles at. #567 measured the corners: 12 -> 16 m of span took the skiff from
   0.488 to 0.333 m2 of `Induced=` and from L/D 7.5 to 8.6, while chord at a fixed span
   moved the bill the OTHER way (0.307 -> 0.366 at 14 m, 0.276 -> 0.333 at 16 m). A bare
   1/span^2 figure (0.488 x (12/16)^2 = 0.275) lands on the 16 x 1.2 corner inside 0.001
   and misses the adopted 16 x 1.5 hull by 21% -- the bill is per system and per unit of
   lift, so a hull that flies 4% slower and trims harder pays more of it at the same
   span. What span costs outright is inertia: the same change halved the roll response
   (#588).
3. **Incidence and trim.** A symmetric section at AoA 0 makes no lift, so an airframe
   with neither incidence nor trim "cruises" by falling. The wing station does NOT trim
   -- it sets stability: the skiff's zero-moment AoA is 2.5 deg while its trimmed hold
   is 4.9 deg, and the tailplane pair is authored at 5 deg of `roll` incidence on top of
   that. `skiff_trim.json` is that same hull with `"trim": 12` on both elevators and
   nothing else changed, and once its phugoid damps it holds 4.9 deg of AoA gliding at
   47..50 m/s, sinking 6.5 m/s; hands off, the hull flies 50..64 m/s at 2.5 deg and
   sinks 10-12 m/s. So trim is either authored incidence or a held elevator setting,
   decided from a measurement -- never a launch condition: a stable hull rotates to its
   own zero-moment AoA inside a second whatever attitude it spawns in (#569).
4. **Tail.** Pitch: a tailplane pair (a `wing_r1h1` pair) with elevators behind it.
   Yaw: a `rudder_r*`. Both are needed; a glider with no pitch surface cannot trim.
   Hang a control surface off the TRAILING EDGE of the surface it hinges to, with a
   surface `point` plus `normal` -- not with a `z` that slides it inside the part it is
   bolted through (#570). The tree parent need not be that surface: the skiff's rudder
   is a child of the ENGINE and hangs off the FIN's trailing edge at 3.95 m. The line
   to hold is the hinge: two plates may MEET along one line (aileron and wing touch at
   -1.95, rudder and fin at -3.55) and a tab may overlap a little (the elevators stand
   0.05 m behind the tailplanes, 7% of their chord), but a chord that vanishes inside
   another plate has no hinge the law could honor if the lift model ever wanted one.
   The skiff's ailerons used to sit 0.5 m of their 0.7 m chord inside the wing and the
   rudder half its chord inside the fin. Measure before believing the fix matters to
   the air: the grouping merges a flap into the surface it is bolted through either way
   -- four lifting systems before #570, four after.
5. **Section**: profile cd 0.010 (smooth), not 0.03 (the old faceted plate).
6. Then measure and pin: L/D, cruise speed, static margin, stall margin.
   `e2e/aoa_polar.py --ship res/ships/NEWSHIP.json --trims=-12,0,6,12` walks the elevator
   trim and prints one row per held angle of attack -- Cd, the union area, the bill split
   the force actually charges (`1.2 x Cd x A + Profile + Induced`), `Ld=`, SM and `|tau|`.
   It sweeps TRIM rather than asking the bed for an angle because of item 3: `aoa=` on
   `--startship` only sets the spawn attitude, and the hull rotates away from it inside a
   second (#569), so an asked angle is not a polar input. `|tau|` a few hundred N m is the
   proof a row is moment-balanced; 20-40 kN m means the hull is fighting the air and the
   reading is the fight, not the shape (#1211 asked for this rig; #1237 is what it found).

## Landing gear (the ground route)

`skiff_gear.json` is the skiff plus a tricycle gear: a `gear_nose` under the pod and a
`gear` pair under the tank. The ground law is `src/wheel.h` (a spring-damper along the
contact normal plus a friction-circle tire force), applied per substep at each wheel's
contact patch by `Vehicle::applyGroundForces` -- the same one-body force applier as aero
and thrust, so staging/docking/save all work unchanged. What the mount has to get right:

- **The part frame is fixed**: axle along X, rolling direction +Y, strut up +Z, origin at
  the axle. The surface node is authored at the strut top (`+Z`), so the gear hangs below
  the belly it is bolted to. The `angle` shorthand clocks it about the parent's stack axis
  (`270` = belly); the rolling direction then lands along the nose, which is what the law
  reads. A gear mounted with its rolling axis across the nose scrubs sideways instead of
  rolling.
- **Mains slightly behind the COM, nose wheel forward.** The skiff's mains sit at tank
  `z: -0.3` (aft of the COM) and the nose wheel at pod `z: +0.5`. Behind-the-COM mains let
  the nose rotate up at speed; mains ahead of it pin the nose down. The stance is narrow
  (the tank is 0.8 m across) -- fine for a first hull, widen it on the wings for a heavier
  one.
- **Only the nose wheel steers** (`gear_nose`, `wheel_steer: 20`); the mains are fixed
  (`gear`, `wheel_steer: 0`). Steering reads the same yaw stick as the attitude law and
  fades out by ~35 m/s so it cannot flip the hull at rotation.
- **Brakes are on at spawn** and toggle with `O` (B is retrograde slew). They are transient
  -- not saved; a load brakes only a near-static ship. The tire law is viscous (no static
  stiction), so an unbraked parked hull creeps a little; brakes hold it.
- **The suspension must clear the collision margins.** A hull and the deck each carry a
  margin (0.1 m default) that sum to the visible gap, and the wheel ray hits the
  margin-inflated deck. Size `wheel_travel - static_compression` above that sum
  (~0.25 m) or the wheel's own hull rides the deck and friction 4.0 scrubs the hull to a
  stop. The shipped gear: travel 0.4 m, spring 25 kN/m, ~0.1 m static compression on a
  main. e2e `flight/850` (rest), `851` (takeoff), `852` (brakes), `853` (steer) pin it.

## What the envelope cases taught

- **Fins must answer sideslip** (a control surface reads its own alpha as well as the
  hinge) or nothing weathervanes. With it, the jet's full-pedal departure became a
  28 deg swing that recovers, and its 88 deg stall-and-recover pull became 15 deg.
  Gated on `LiftingSystem::liftArea` so a flap on a wing does not double-count.
- **Elevators cannot roll.** That was the gap behind #563, now closed the other way: a
  part declaring `control_axis: roll`, hinged on the wing's trailing edge, rolls the
  hull. On `flying-cruise` with the stick held 1-3 s, 0.24 rad/s (14 deg/s) of the
  hull's rate is roll about the nose and the bank reaches 28 deg by t=3 s, 29-31 deg
  later in the run -- reproduce with `--att-log --sim-press 1000,2000,Q` and dot `w`
  onto `nose`. It was 0.40 rad/s and 44 deg by t=3 s until #567 grew the wing: the
  pair's station went 5.40 -> 6.40 m, which is +18% of moment, while 96 kg of wing went
  out to an 8 m tip, which is +88% of the hull's roll inertia. The tabs were left as
  they were and the authority question became #588. The pair's own leverage (8.91 kN m
  of roll, with 240 N m of pitch alongside it) is on #566. Two lessons lived in the
  mount itself: the child's `normal` is what lays the plate flat
  (`normal: [1,0,0]`, spanwise, works; `[0,1,0]` stood it on edge and it still answered
  with 1.33 kN m while its hinge showed full travel -- rig travel is not authority,
  #566/#509), and until #568 the shipped skiff had NO reaction wheel at all, because
  fuselage parts carried no `torque`: on that hull the aero row WAS the whole attitude
  budget (`[slew] alpha=0.000`). The pod hull declares 100 N m, which is 1% of the
  8.91 kN m #566 measured from this aileron pair at full deflection -- decisive for
  pointing a ship out of atmosphere, negligible for rolling this one in it. That pair
  has since moved 0.5 m aft (#570) and 1.0 m outboard (#567), and nothing in the repo
  re-measures the figure: the roll half is priced off the spanwise station, which moved,
  so read 8.91 kN m as #566's pair at #566's station -- now roughly 18% light, and
  unmeasured.
- **One lifting system pays one induced bill** (#556): two panels side by side are one
  AR-4 wing, a bridge (the fuselage) joins roots that do not touch, and a tailplane
  three metres aft is a different system. #570 makes the merge test explicit: a pane
  joins a system only if its span runs across the airframe AND its chord fore-and-aft,
  and its spanwise and chordwise intervals then touch or bridge (`drag.h`, the
  `aLateral` guard). There is no coplanarity test -- the aileron sits 0.02 m off the
  wing's mid-plane and merges anyway -- and a pane whose span runs vertical is never a
  candidate, which is why the fin and the rudder are each their own system even though
  #570 left the rudder touching the fin along exactly one line.

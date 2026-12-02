# Finding 05 - the lift-coverage arithmetic over the shipped catalogue

Written by the parent (not a subagent), 2026-12-02, to put numbers under the report's
first-class claim: *the catalogue is not missing a law, it is missing an opt-in, and the
opt-in is priced by a rule that is already written down.* The rules are the shipped code's,
not invented here:

- `src/shipdef.h:555-577` - `body_lift` is a signed per-part anchor, default 0, "Default 0:
  no hull lifts until a family opts in **WITH re-fitted drag anchors**, because the part's
  `drag_side` already bills a crossflow pressure share (`partCd`'s `drag_side x (1-c^2)`
  weight) and opting in without re-fitting over-charges pressure."
- The same comment states the pair's arithmetic with the catalogue's one opt-in:
  "`drag_cd x drag_side = 1.20 sits inside a real flat plate's 1.17-1.28 broadside, and
  `body_lift / (2 sqrt(drag_side x drag_forward)) = 1.03` keeps the pair's best glide at the
  ~1:1 a plate can do."
- `tests/test_aerosweep.cpp:1463-1699` (`test_the_lifting_body_pair_is_fitted`) pins, for
  **every** opted-in catalogue part: broadside `drag_cd x lastDragCd` in `1.17..1.28`
  (`:1594`), measured `L/D` peak within a few percent of the closed form
  `ldWant = body_lift / (2 sqrt(drag_side x drag_forward))` and `ldWant <= 1.05` (`:1655`),
  peak normal force `cnPeak <= 2.0 qS` (Newtonian's ceiling), `cn10 > 2 sin^2 10` with the
  #1141 comment attached, and the base-in-120 reversal paying `drag_backward`.

So two numbers answer "may this part lift?": the **broadside bill** (is the drag half honest
as a plate?) and the **legal `body_lift` ceiling** `1.05 x 2 sqrt(drag_side x drag_forward)`
(would the pair glide better than a plate can?). Reproduce with
`python3 tmp/night14/coverage_math.py` (this file is its output, verbatim, plus notes).

## What the run says

```
parts: 85
lifting-surface parts (lift_area or control_area): 11
body_lift parts: ['liftbody_4m']
parts with any *_sup anchor: 62

family           n    broad  ceil_lo  ceil_sup   mass lo  verdict on the broadside bill
tank            10     1.32    2.202     2.346      41.5  1.32 OVER (+3%)
adapter          6      1.2    1.992     2.124      55.6  1.20 in band
capsule          5 0.96/1.08 1.111/1.992 1.225/2.346     215.6  0.96 UNDER (-18%) 1.08 UNDER (-8%)
nose             5     1.08 0.772/1.179 0.853/1.146/2.113      13.0  1.08 UNDER (-8%)
jet_tank         4     1.32    2.202     2.346      13.3  1.32 OVER (+3%)
decoupler        4     1.08    2.089     2.346        40  1.08 UNDER (-8%)
reaction         3     1.08    2.089     2.346      99.9  1.08 UNDER (-8%)
battery          3     1.08    2.089     2.346     858.4  1.08 UNDER (-8%)
rtg              3     1.08    2.089     2.346     117.0  1.08 UNDER (-8%)
engine           3      1.2    1.992     2.003       500  1.20 in band
orbital          3      1.2    1.992     2.003     166.7  1.20 in band
mono             3     1.08    2.089     2.346      10.4  1.08 UNDER (-8%)
docking          3     1.08    2.089     2.346        50  1.08 UNDER (-8%)
ladder           3      1.2    1.878     1.878       1.2  1.20 in band
jet              2      1.2    0.813 1.08/1.251      43.8  1.20 in band
gear             2     1.08    1.782     1.782      30.0  1.08 UNDER (-8%)
nuclear          1      1.2    1.992     2.003       900  1.20 in band
fuel_tank        1     1.32    2.202     2.346      83.0  1.32 OVER (+3%)
rcs              1     1.32     2.31      2.31      12.0  1.32 OVER (+3%)
kerbal           1     1.08    1.409     1.892      87.0  1.08 UNDER (-8%)
cargo            1     1.32    2.202     2.346     249.7  1.32 OVER (+3%)
materials        1     1.08    2.089     2.346      46.8  1.08 UNDER (-8%)
barometer        1     1.08    2.089     2.089        10  1.08 UNDER (-8%)
thermometer      1     1.08    2.089     2.089        10  1.08 UNDER (-8%)
chute            1     1.08    1.543     1.543     150.0  1.08 UNDER (-8%)
leg              1     1.08    1.782     1.782      40.0  1.08 UNDER (-8%)
fuel             1      0.0      0.0       0.0       0.0  0.00 UNDER (-100%)
liftbody         1      1.2    0.664     0.664       128  1.20 in band

best glide per unit body_lift, subsonic anchors -> supersonic anchors:
family           n  glide sub  glide sup    shift
tank            10     0.4767     0.4476    -6.1%
adapter          6      0.527     0.4943    -6.2%
capsule          5 0.527/0.9449 0.4476/0.8568   -15.1%
nose             5 0.8909/1.3608 0.4969/0.9161/1.2315   -44.2%
jet_tank         4     0.4767     0.4476    -6.1%
decoupler        4     0.5025     0.4476   -10.9%
reaction         3     0.5025     0.4476   -10.9%
battery          3     0.5025     0.4476   -10.9%
rtg              3     0.5025     0.4476   -10.9%
engine           3      0.527     0.5242    -0.5%
orbital          3      0.527     0.5242    -0.5%
mono             3     0.5025     0.4476   -10.9%
docking          3     0.5025     0.4476   -10.9%
ladder           3      0.559      0.559    +0.0%
jet              2      1.291 0.8393/0.9727   -35.0%
gear             2     0.5893     0.5893    +0.0%
nuclear          1      0.527     0.5242    -0.5%
fuel_tank        1     0.4767     0.4476    -6.1%
rcs              1     0.4545     0.4545    +0.0%
kerbal           1     0.7454     0.5549   -25.6%
cargo            1     0.4767     0.4476    -6.1%
materials        1     0.5025     0.4476   -10.9%
barometer        1     0.5025     0.5025    +0.0%
thermometer      1     0.5025     0.5025    +0.0%
chute            1     0.6804     0.6804    +0.0%
leg              1     0.5893     0.5893    +0.0%
liftbody         1     1.5811     1.5811    +0.0%

hull parts by broadside bill (n=74): {'under 1.17': 38, 'in band': 19, 'over 1.28': 17}
hull parts with no drag anchors: ['fuel_link']

per-part detail (hull families only, sorted by legal ceiling):
  rcs_box                broad 1.32  ceil  2.31 sub /  2.31 sup   body_lift 0.00  mass     12.0
  jet_tank_r0.4h2        broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass     13.3
  jet_tank_r1h1          broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass     41.5
  jet_tank_r1h3          broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    124.5
  jet_tank_r1h5          broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    207.6
  fuel_tank              broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass     83.0
  tank_r1h1              broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass     41.5
  tank_r1h3              broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    124.5
  tank_r1h5              broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    207.6
  tank_r1.5h1            broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass     93.4
  tank_r1.5h2            broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    186.8
  tank_r1.5h3            broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    280.2
  tank_r1.5h5            broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    467.1
  tank_r2.25h1           broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    210.2
  tank_r2.25h3           broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    630.5
  tank_r2.25h5           broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass   1050.8
  cargo                  broad 1.32  ceil  2.20 sub /  2.35 sup   body_lift 0.00  mass    249.7
  reaction_wheel         broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     99.9
  reaction_wheel_r1.5h0.375 broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    337.1
  reaction_wheel_r2.25h0.5625 broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass   1137.8
  battery                broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    858.4
  battery_r1.5h0.375     broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass   2897.1
  battery_r2.25h0.5625   broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass   9777.7
  rtg                    broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    117.0
  rtg_r1.5h0.375         broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    395.1
  rtg_r2.25h0.5625       broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass   1333.3
  mono_tank_r1           broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     10.4
  mono_tank_r1.5         broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     35.0
  mono_tank_r2.25        broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    118.2
  decoupler_r1           broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     50.0
  decoupler_r1.5         broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     75.0
  decoupler_r2.25        broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    110.0
  decoupler_radial       broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     40.0
  docking_port_r1        broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     50.0
  docking_port_r1.5      broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     75.0
  docking_port_r2.25     broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass    110.0
  materials_pod          broad 1.08  ceil  2.09 sub /  2.35 sup   body_lift 0.00  mass     46.8
  barometer              broad 1.08  ceil  2.09 sub /  2.09 sup   body_lift 0.00  mass     10.0
  thermometer            broad 1.08  ceil  2.09 sub /  2.09 sup   body_lift 0.00  mass     10.0
  capsule_cyl_r1h2       broad 1.08  ceil  1.99 sub /  2.35 sup   body_lift 0.00  mass   1142.5
  engine                 broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass    500.0
  engine_r1.5h3          broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass   1125.0
  engine_r2.25h4.5       broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass   2531.2
  orbital_engine         broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass    166.7
  orbital_engine_r1.5h1.5 broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass    375.0
  orbital_engine_r2.25h2.25 broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass    843.8
  nuclear_engine         broad 1.20  ceil  1.99 sub /  2.00 sup   body_lift 0.00  mass    900.0
  adapter_r1to1.5        broad 1.20  ceil  1.99 sub /  2.12 sup   body_lift 0.00  mass     55.6
  adapter_r1to2.25       broad 1.20  ceil  1.99 sub /  2.12 sup   body_lift 0.00  mass    145.9
  adapter_r1.5to1        broad 1.20  ceil  1.99 sub /  2.12 sup   body_lift 0.00  mass     55.6
  adapter_r1.5to2.25     broad 1.20  ceil  1.99 sub /  2.12 sup   body_lift 0.00  mass    187.7
  adapter_r2.25to1       broad 1.20  ceil  1.99 sub /  2.12 sup   body_lift 0.00  mass    145.9
  adapter_r2.25to1.5     broad 1.20  ceil  1.99 sub /  2.12 sup   body_lift 0.00  mass    187.7
  ladder                 broad 1.20  ceil  1.88 sub /  1.88 sup   body_lift 0.00  mass      5.0
  ladder_1m              broad 1.20  ceil  1.88 sub /  1.88 sup   body_lift 0.00  mass      2.5
  ladder_0.5m            broad 1.20  ceil  1.88 sub /  1.88 sup   body_lift 0.00  mass      1.2
  gear                   broad 1.08  ceil  1.78 sub /  1.78 sup   body_lift 0.00  mass     30.0
  gear_nose              broad 1.08  ceil  1.78 sub /  1.78 sup   body_lift 0.00  mass     30.0
  leg                    broad 1.08  ceil  1.78 sub /  1.78 sup   body_lift 0.00  mass     40.0
  chute                  broad 1.08  ceil  1.54 sub /  1.54 sup   body_lift 0.00  mass    150.0
  kerbal                 broad 1.08  ceil  1.41 sub /  1.89 sup   body_lift 0.00  mass     87.0
  nose_cap               broad 1.08  ceil  1.18 sub /  2.11 sup   body_lift 0.00  mass     13.0
  nose_cap_r1.5h0.75     broad 1.08  ceil  1.18 sub /  2.11 sup   body_lift 0.00  mass     43.9
  nose_cap_r2.25h1.125   broad 1.08  ceil  1.18 sub /  2.11 sup   body_lift 0.00  mass    148.2
  capsule                broad 0.96  ceil  1.11 sub /  1.23 sup   body_lift 0.00  mass    499.8
  capsule_r0.5h1.5       broad 0.96  ceil  1.11 sub /  1.23 sup   body_lift 0.00  mass    215.6
  capsule_r1.5h3         broad 0.96  ceil  1.11 sub /  1.23 sup   body_lift 0.00  mass   1686.9
  capsule_r2.25h4.5      broad 0.96  ceil  1.11 sub /  1.23 sup   body_lift 0.00  mass   5693.3
  jet                    broad 1.20  ceil  0.81 sub /  1.25 sup   body_lift 0.00  mass    700.0
  jet_r0.25h1            broad 1.20  ceil  0.81 sub /  1.08 sup   body_lift 0.00  mass     43.8
  nose_cone_r1h2         broad 1.08  ceil  0.77 sub /  1.15 sup   body_lift 0.00  mass     52.0
  nose_cone_r1h3         broad 1.08  ceil  0.77 sub /  0.85 sup   body_lift 0.00  mass     78.0
  liftbody_4m            broad 1.20  ceil  0.66 sub /  0.66 sup   body_lift 0.65  mass    128.0
  fuel_link              broad 0.00  ceil  0.00 sub /  0.00 sup   body_lift 0.00  mass      0.0
```

## Reading it

1. **Coverage today:** 85 catalogue entries, **11** lifting-surface defs (`lift_area` or
   `control_area`), **1** hull with `body_lift` (`liftbody_4m`, 0.65). 62 of 85 carry
   `drag_*_sup`. So "some parts produce lift and others not" is literally true: every
   cylinder, cone, sphere and box the player can stack - engines, tanks, adapters, pods,
   capsules, cargo, docking ports, RTGs, legs - is a pure drag body by authorship, not by
   physics. `fuel_link` is the one entry with no drag anchors at all (a connection
   pseudo-part; whether it should carry a bill is its own question).
2. **The broadside half is the blocker, not the lift half.** Of the 74 hull parts,
   **19 bill inside** the flat plate's 1.17-1.28 (at 1.20: adapters, engines, orbital
   engines, ladders, jets, `nuclear_engine`, `liftbody_4m`), **17 are over** - the whole
   tank family (`fuel_tank`, `tank_*`, `jet_tank_*`, `cargo`, `rcs_box`) at 1.32, i.e.
   **3% over** the plate - and **38 are under** (most at 1.08, capsules at 0.96: **8-18%
   under**). So the drag half needs re-fitting almost everywhere, but only by a few percent
   either way, which is exactly the "opt in WITH re-fitted drag anchors" the shipdef comment
   asks for. The under-billers matter differently: they already charge less crossflow than a
   plate, and #1140 notes an under-fitted pair passes the test quietly, so nothing today
   would notice them being wrong.
3. **The legal ceiling is not the constraint for blunt hulls.** A `tank_r1.5h3` could carry
   `body_lift` up to 2.20 - more than three times `liftbody_4m`'s 0.65 - before its pair
   glides better than a flat plate. Any physically plausible value for a cylinder (its
   actual lift comes from the chine/asymmetry of a stacked hull, not from a plate's
   circulation) is far below that. What stops a tank opting in is #1141's over-billing of
   thick parts below ~25 deg AoA and the pinned flight bands, not the pair ceiling.
4. **Blunt hulls are nearly regime-stable, so #1210 does not gate this work.** Read the
   same anchors as the pair's best glide per unit `body_lift`: tank 0.4767 sub -> 0.4476
   sup (-6.1%), adapter 0.527 -> 0.4943 (-6.2%), engine 0.527 -> 0.5242 (-0.5%),
   liftbody 1.5811 -> 1.5811 (0%). The families whose glide moves are the **slender/flat**
   ones - `nose_*` -44%, jets -35%, `kerbal` -26%. That is the same split #1210 is about
   (a blunt body's wave drag steps; a slender body's ramps), and it says the blunt-body
   opt-in can proceed while #1210 stays open.

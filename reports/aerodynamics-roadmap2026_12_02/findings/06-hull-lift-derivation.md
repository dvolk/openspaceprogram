# Finding 06 - no instrument derives a blunt hull's `body_lift`, and the pair rule is loosest where lift is least credible

Written by the parent 2026-12-03, while attempting roadmap §5 R1 step 4 ("opt in the
families that read as lifting sections, **with derived values**, boxy/probe parts first").
The attempt did not produce an opt-in. It produced a measurement that says why that step
cannot be taken with what the repo owns, and a shape of the pair rule that nobody had said.

Both numbers below come from tools in the tree. Reproduce with:

```
make aero-faceprobe                                                       # utils/aero_faceprobe.cpp
build/linux-v2-znver3/tools/aero_faceprobe --part rcs_box                  # one def
python3 reports/aerodynamics-roadmap2026_12_02/findings/survey_lift_slope.py   # all 75 hull defs
```

## What was added, and what it is not

The face probe (`make aero-faceprobe`) has always integrated **Cd** over a shipped hull mesh,
and that integral authored the 62 `drag_*_sup` anchor sets. R1 step 4 needs the same thing on
the lift side, so the probe now carries a signed low-alpha **lift slope** too: the flow
rotates about the part's own X axis in 1-6 deg steps, and `cl = bias + slope x alpha` is
fitted by least squares and printed beside the authored `body_lift`.

It is in the kernel's own units, which is the only reason the number is worth printing:

- the reference area is the **struck projected area at the same alpha**, which is what the pass
  bills as that part's `visible` silhouette (`aeroSilPartVis`, #945) - not some other area;
- the lift direction is `drag.h::bodyLiftForce`'s own `ahat = axisW - uhat cosA`, rebuilt in
  the probe's frame as `(0, cos a, sin a)`, so a positive slope means the kernel would need a
  positive `body_lift` to lift up at positive alpha;
- it is **signed**, and the bias is kept off the slope. A fit through the origin charges a
  midplane-asymmetric section's alpha-0 normal force as if it were lift; the shipped
  `liftbody_4m` has exactly that force (`bias -0.030`), and it is #1369's couple.

What it is not: a source for `body_lift`. Newtonian impact theory has no viscosity, no
circulation and no leeward suction. Over a closed body at low alpha it does not merely
under-predict lift, it gets the **sign** wrong.

## The survey: 64 of 74 hull defs measure a NEGATIVE lift slope

From `06-survey-output.txt` (the survey script's output, verbatim):

```
75 hull defs, 74 with a mesh, 74 slopes measured
negative slope: 64   positive: 10   median slope: -1.525
```

The sign tracks the front face, which is the tell that the integral is pricing the cap
rather than the section:

| front face | n | slope per rad | examples |
| --- | --- | --- | --- |
| flat (Newtonian Cd head-on > 1.9) | 57 | **-1.982 … -0.354** | engine/adapter/nuclear/jet -1.982, battery / mono_tank / decoupler / dock port -1.915, rcs_box -1.525, cargo -1.508, tanks -1.508 |
| in between (0.5-1.9) | 8 | -1.185 … +0.186 | nose_caps -1.185, adapters -0.46, kerbal +0.186 |
| pointed (Cd < 0.5) | 9 | **+0.680 … +1.712** | gear / gear_nose +1.712, nose_cone_r1h3 +1.576, capsule_r0.5h1.5 +1.505, capsule family +1.268, leg +0.680 |

A cap of area `A` with its normal along the axis contributes `-2 A sin a cos a` across the
flow, so the tilt of the face the union **already bills** as `drag_forward` dominates whatever
the section does. Opt a blunt family in at its own fit and it pays for its front face twice -
once as drag, once as down-lift.

That inverts R1's family order. The step says boxy/probe first, round cylinders last, on the
grounds that a bare circular cylinder has almost no circulation lift. The measurement agrees
about the cylinders and disagrees about the boxes: the parts whose own mesh reads as lifting
sections are the **noses** (cones, capsules, gear legs), and they are the smallest-area,
shortest-lever hulls in the catalogue.

And the shipped opt-in disagrees with the integral outright: `liftbody_4m` measures **-0.504**
while authoring **+0.65**. That is not a contradiction to resolve - 0.65 was never derived
from a mesh. It was SOLVED as a pair against its drag anchors (#1107).

## The pair rule is loosest exactly where lift is least credible

Finding 05's legal ceiling is `body_lift <= 1.05 x 2 sqrt(cdSide x cdForward)`, pinned by
`tests/test_aerosweep.cpp::test_the_lifting_body_pair_is_fitted`. Laid beside the measured
slopes:

| def | cdF | cdS | pair ceiling | measured slope | authored |
| --- | --- | --- | --- | --- | --- |
| rcs_box | 1.1 | 1.1 | **2.310** | -1.525 | - |
| cargo | 1.0 | 1.1 | 2.202 | -1.508 | - |
| battery | 1.1 | 0.9 | 2.089 | -1.915 | - |
| tank_r1.5h3 | 1.0 | 1.1 | 2.202 | -1.508 | - |
| liftbody_4m | 0.1 | 1.0 | 0.664 | -0.504 | **0.65** |
| nose_cone_r1h3 | 0.15 | 0.9 | **0.772** | +1.576 | - |
| capsule | 0.35 | 0.8 | **1.111** | +1.268 | - |

The ceiling scales with `sqrt(cdSide x cdForward)`, so it is **widest for the bluntest
parts**: the pair gate would happily let `rcs_box` carry `body_lift` 2.2, because the gate only
asks "does this glide better than a flat plate can" - and a brick with cd 1.1 on every face has
an enormous allowance. It cannot see that the brick does not lift. Conversely the two families
whose geometry genuinely deflects flow are capped **below** their own measured slope.

So the two instruments the repo owns bound `body_lift` from one side each, and neither prices
it: the pair rule says what a family may not do, the face integral says what a blunt family
would do if the air had no circulation. The missing instrument is a **lift model** - a
subsonic, fineness-ratio `cl_alpha` - and the repo has none. Step 5's "band becomes a
fineness-ratio function built from step 1's blend" names the same gap from the drag side: the
probe's integral is a *supersonic* instrument (it authored the `*_sup` anchors, and the
subsonic anchors are authored by hand beside it), so it cannot supply the subsonic half of
the pair either.

## What opting the boxy family in actually buys, measured

Not a refusal on theory alone - the consequence was swept before deciding. 11 boxy/probe defs
(`rcs_box`, `cargo`, 3x battery, 3x reaction_wheel, 3x docking_port) at `body_lift 0.83`,
`xr2` at 8500 m / Mach 0.3, `--aero-sweep` with `--sweep-rate=-0.2,0,0.2`, differenced against
the shipped catalogue:

```
alpha   SM base    SM opt-in | CLa base   CLa opt-in | L/D base  L/D opt | BodyCdA opt-in
   -4   0.674087   0.667847  |   135.527     135.920  |  -2.939   -2.946  |   0.0278
    0   0.676244   0.668434  |   135.858     136.165  |  -0.746   -0.746  |   0.0000
    4   0.678402   0.671735  |   135.527     135.831  |   2.370    2.376  |   0.0215
   12   0.682802   0.678658  |   132.889     133.175  |   2.694    2.700  |   0.0684

dtauP/drate (Nm per rad/s): alpha 4  -10718.2 -> -10773.9   (damping, and slightly better)
```

That is `CLa` **+0.23%**, static margin **0.6784 -> 0.6717** (a 1% loss, still positive),
damping stays negative at every attitude, `L/D` +0.2%. §3.4's warning that "a 2% lift change
still moves L/D ~11% on a drag-limited airframe" does not rescue it: this is 0.2%, on the one
airframe in the beds that already has a wing.

The product R1 sells is the **drag re-fit** (50-500%, §3.4), not the lift. And the drag
re-fit needs the subsonic fineness-ratio law the probe does not contain.

## What this changes in the plan

- **R1 step 4's "derived values" instrument does not exist.** The boxy/probe family refuses,
  with a named reason (#1141 plus this finding), not a shrug - which is exactly what R1's
  exit criterion asks for ("`body_lift > 0` … or the generator carries a reason string naming
  the refusing ticket").
- **The family order is inverted by the measurement.** If any family after this gets a
  derived value, the pointed hulls are the ones whose mesh argues for it; and their pair
  ceiling, not their slope, would set the number.
- **A prerequisite moves ahead of the opt-ins:** a subsonic `cl_alpha` by fineness ratio
  (for lift) and the same fineness function on the drag pair (for step 5). One instrument
  answers both halves of the pair, in the order §5 insists they land. **Ticketed as #1383**,
  which is also the ticket a refusing family's reason string names.

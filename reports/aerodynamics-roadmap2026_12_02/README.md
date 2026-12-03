# Aerodynamics realism: where we are, and a staged plan

Written 2026-12-02. This is a snapshot of the flight model's realism as measured against the
code and the catalogue, plus a staged plan for the next several weeks of work. It is not a
work order and it changes nothing. The evidence is beside it:

| file | what it is | checked by |
|---|---|---|
| `findings/01-force-pipeline.md` | every aero law in `src/drag.h`, where each force lands, which parts silently do not participate | `findings/01-check.md` |
| `findings/02-tracker-inventory.md` | 199 aero/flight issues, themed; 16 gaps the tracker has no ticket for | `findings/02-check.md` |
| `findings/03-witness-coverage.md` | what the 66 unit tests and 664 e2e cases actually pin about the air | `findings/03-check.md` |
| `findings/04-prior-direction.md` | the four plans this project already wrote, its stated philosophy, its do-not-do list | `findings/04-check.md` |
| `findings/05-lift-coverage-math.md` | the lift/drag pair arithmetic over all 85 catalogue parts (86 today) | was `tmp/night14/coverage_math.py`, gitignored; the live form is `test_aerosweep`'s `test_the_lifting_body_pair_is_fitted` on `make test` |
| `findings/06-hull-lift-derivation.md` | what a hull mesh can actually prove about low-alpha lift: 74 defs surveyed, **64 with a negative slope**, and why the pair ceiling is loosest exactly where lift is least credible | `findings/06-survey-output.txt` is that survey verbatim; re-derive with `python3 findings/survey_lift_slope.py` |
| `findings/08-build-pad-cannot-price-hull-lift.md` | #1108's recipe, implemented and reverted: it reads `+0.1467 m` on the stack flight calls `-0.183333 m`, because the silhouette area is a property of the arrangement and not of any part | the case comment on `test_stability`'s `test_a_lifting_hull_is_outside_the_build_readout`, which carries both mutants and the commands |
| `findings/09-who-pays-the-axial-bill.md` | #1383's instruments, measured before anyone authors a law: 6 of the 9 defs whose mesh reads as lifting are **gate-bound**, and who owns the bill turns out to depend on the arrangement and on which force is asked about — `fuel_tank` carries 53–97% of the axial bill on four shipped hulls and 58–77% of the crossflow bill, while on `heavy_asp` pucks take the head-on bill and hold 0.4% of the crossflow one | `09-who-pays-output.txt`, `09-fineness-output.txt`; re-derive with `python3 utils/aero_who_pays.py` and `python3 utils/aero_fineness.py`. Carries a dated correction of this finding's first conclusion |
| `06-correctness-review.md` | 88 claims of this report checked: 65 confirmed, 18 wrong, 5 imprecise | corrections merged into this file |
| `07-conceptual-review.md` | the plan reviewed for ordering, omissions and falsifiability, with live A/B probes | positions merged into this file |

Each findings file was written by a separate investigator and then fact-checked by a separate
verifier against the tree and the tracker; each review was written by a reviewer that had not
written the thing it reviewed. Corrections were folded in rather than appended, so this file
is the current state. Where this report states a number, it should be traceable to one of
them or to a command in this file.

### Amended 2026-12-03

A day of flying the hull this plan shipped refuted the plan's most load-bearing step, so the
file is corrected in place, the same way `06` and `07` were folded in. What changed, briefly:

- **R1 step 2 was wrong.** It required a geometry-derived `−k·ω` rate-damping law before the
  tank family, on the premise that the game has no such term. It does have one — emergent
  from each part's own `ω × r` flow (`drag.h::localFlow`, #483) — and `--sweep-rate` measures
  it on the unwinged `heavy_asp` (#1377). There is no law to write. What is missing is
  §3.6's **stability ceiling** — filed as #1380 while this amendment was written, because the
  tracker had no ticket for it and R1 had no other answer to the static sign.
- **§10** answered "damping before or after coverage? — before." Neither: the gate, not a law.
- **§9** listed four next commits. Three landed outright, one landed by half: its third item
  bundled #1141's α-shape decision — decided — with the moment/stability gate, which did not
  happen and is now #1380.
- **Counts moved:** 86 defs, 75 hulls, and **two** hulls that lift (`liftbody_4m`,
  `liftbody_2m`), not one.
- The flyable artefact R0 asked for **tumbles itself over in ~50 s** (#1369, open), which is
  what makes the gate the next commit rather than a later one.

The as-written version is in git (`git log --follow` this file). The probe tables in §3.1–§3.2
are 2026-12-02 measurements off scratch catalogues and have not been restated.

---

## 0. How to read this if the vocabulary is new

Four terms do almost all the work in this document. (`Aerodynamics for Naval Aviators` uses
the same ones.)

- **q — dynamic pressure.** `q = ½·V²ρ`. Every aero force is `q × (an area) × (a
  coefficient)`. The `[drag]` ship row prints no q, so you rebuild it from `rho` and `|v|` —
  a documented trap, because `|v|` is *ground* speed and wind can double or halve q (#1221
  added `tas=` for exactly this). q does exist per part on the `[surface]` rows of the same
  `--drag-log` (`tick.cpp:1726`) and in the UI, but never as a ship number and never as a
  peak along the path.
- **Alpha (α) — angle of attack.** The angle between where the air is coming from and the
  thing it meets. Lift is roughly proportional to α up to a point.
- **That point — stall.** Past a critical α the flow leaves the surface and lift falls off.
  Our law droops to nothing by 2× the authored `stall_angle` (`drag.h:587 liftCurve`).
- **L/D — glide ratio.** How far you go per metre of altitude lost. It is the single number
  that decides whether a plane is *good*, and in our model it is not tunable directly: it
  falls out of the ratio between a part's lift anchors and its drag anchors. This is why the
  pairing rule (§3) is the gate on everything.

Two more that matter for the fast end:

- **Induced drag** — the price of making lift (`drag.h:1762`); big and slow, small and fast.
- **Wave drag** — the price of pushing through the sound barrier (`drag.h:562`); grows as
  `4(t/c)²/√(M²−1)`, i.e. it cares about *thickness*, and it is the reason a fat hull is
  hopeless at Mach 2 no matter how clean it is.

And one that decides the plan's order more than any other:

- **Static margin (SM).** How far behind the centre of mass the centre of lift sits, in
  metres. Positive means the airframe wants to return to its trim angle; negative means it
  wants to diverge from it. An airframe can have a fine L/D and still be unflyable because
  its SM went negative. Nothing in our catalogue, our tests or the first draft of this plan
  constrained SM for hull lift. §3.2 measures what that costs.

---

## 1. What the flight model is, measured

### 1.1 The laws that exist

Nine force laws — plus the regime join and the silhouette credit that bill them — all in
`src/drag.h`, all applied from the drag pass in `vehicle.cpp`:

| what it does | law | whose validity is honestly bounded |
|---|---|---|
| axial quadratic drag | `dragForce` 335 | no α, no Mach by itself — the blending is elsewhere |
| attitude-blended three-anchor hull cd | `partCd` 2015, `mixAnchor` 2056 | forward/side/backward anchors only |
| the sub→supersonic join on those anchors | `regimeMix` 486 (0.75–1.25 band, `:475-476`) | shared by cd, lift slope and wave drag |
| Mach-corrected lift slope | `liftSlopeMach` 492 | Prandtl-Glauer subsonic, Ackeret (`4/√(M²−1)`) supersonic |
| wave drag | `waveCd` 562 | **surfaces only** — thin 2-D sections, t/c capped at 0.3 |
| circulation lift on surfaces, with stall | `liftCurve` 587, `liftForce` 602 | symmetric sections; no camber |
| whole-wing aspect ratio + induced drag | `classifyLiftingSystems` 1838, `inducedCd` 1762 | groups panels into one wing |
| exact silhouette union, area/cd/cp credited once | `projectHull` 905, `unionProjectedArea` 1192, `silhouetteBill` 1268 (#945) | the ±75–90° rim; interleaved depths |
| crossflow normal force on a hull (the "weathervane") | `sideStripCdA` 2079 (#947) | slender bodies; cancels when exposed |
| **body lift** (opt-in hull lift) | `bodyLiftCdA` 2111, `bodyLiftForce` 2131 (#1097) | only parts that opt in *with* re-fitted drag |
| control surfaces through deflection | `controlForce` 2232, `hingeSlew` 2580 (#1219) | deflection only — see §4 |

The full law → valid-for → NOT-valid-for → witness table is `findings/01-force-pipeline.md`
§7, and it is worth reading once in full.

### 1.2 What the catalogue applies them to

`res/data/parts.json` is generated by `utils/art/gen_parts.py`: **86 entries** (85 when this
was first written; `liftbody_2m` joined since).

- **11** are lifting surfaces (`lift_area` or `control_area`): 5 wings, 2 rudders,
  2 elevators, 2 ailerons. There is no `elevon` and no `fin` def — `fin_*.obj` is the
  rudder/aileron *mesh*.
- **2** are hulls that lift: `liftbody_4m` and `liftbody_2m`, both `body_lift 0.65`. #1231
  landed them as palette parts, not fixtures — a player can buy either today, and #1369 is
  what happens when they do.
- **62** carry `drag_*_sup` supersonic anchors — the #635 work that shipped 2026-11-26.
- **75** are hulls (tanks, adapters, engines, capsules, pods, cargo, probes, legs, RTGs).
  All but those two are pure drag bodies by authorship.

Re-derive the five counts above — the command prints four numbers, and the 75-hull row is
the first minus the second — with
`python3 -c "import json;p=json.load(open('res/data/parts.json'))['parts'];print(len(p),sum(bool(x.get('lift_area') or x.get('control_area')) for x in p),sum(bool(x.get('body_lift')) for x in p),sum(bool(x.get('drag_forward_sup') or x.get('drag_side_sup') or x.get('drag_backward_sup')) for x in p))"`,
which reads `86 11 2 62` today.

And measured, today, on the ships we ship:

```
skiff      BodyCdA=+0.00 on all 25 rows (13 parts; |L| walks 3.5..6.3 kN across them)
xr2        BodyCdA=+0.00 on all 25 logged rows; silhouette A 4.20..6.02 m2 (median 4.77),
           SM +0.68 on every row, Ld 0.01..2.79 (median 2.03)
liftbody   BodyCdA=+0.38 .. +2.38 at time-accel 1; +0.10 .. +2.36 on the 1097-a bed
```

Reproduce: `SDL_VIDEODRIVER=offscreen ./osp --time-accel 1 --startship
xr2,res/ships/xr2.json,Kerbin,flying-cruise --sim-steps 1500 --drag-log --no-paint`.

So the game's biggest spaceplane gets **no lift at all from its own body**, and the only
thing in the whole catalogue that does is a part the VAB palette admits is a fixture.

### 1.3 Three structural facts that shape every decision below

1. **There is no aerodynamic damping law.** No `−k·ω` term exists anywhere; Bullet's own
   damping is zero by default. All damping is *emergent* from `localFlow`'s `v_rel + ω×r`
   (`drag.h:852`) — a point on a rotating body meets the air at a different speed. That gives
   damping for free where there is area far from the axis, and gives **none** where it matters
   most: a neutral control surface produces no force however fast the airframe swings
   (`vehicle.cpp:5800`), past the stall angle a spinning wing *feeds* its own tumble instead
   of damping it (#487, open, High), and roll damping in particular is nearly nothing. Hull
   lift lands at the part's projected silhouette centroid, near the middle of a stack — which
   the first draft took to mean the damping there is negligible, and **#1377 measured that
   wrong**: a hull at the centre of a 51-part stack still rides the other parts' `ω×r`, and the
   hull-lift kernel's own damping share is **−8.7e4 N·m per rad/s** at α 0 on `heavy_asp`,
   lifting the total from −3.7e5 to −4.6e5 (`--sweep-rate`). Those three figures are one scratch
   catalogue: every hull def at `body_lift` **1.0**. The restatements below re-derive the same
   thing at the shipped hulls' 0.65, where the share is −5.65e4 and the total −4.29e5 — the
   sign and the lesson are the same, the numbers are not interchangeable. Hull lift lands where
   the *first* moment of the distribution cancels. That is a static-margin problem, not a
   damping one.
2. **Coverage is mostly by authorship, not physics.** The law exists; the opt-in does not.
   That is the single biggest realism hole in the subsonic end and §3 quantifies it. One
   caveat worth carrying with the one-liner: for thick sections the *kernel* is also wrong
   (#1141 — a hull bills body lift on the silhouette it shows now, so below ~25° it beats a
   Newtonian plate), so blunt hulls are not simply "there and unused".
3. **The measurement is printed, not pinned.** `tests/test_aerosweep.cpp` *is* the #655
   bench — one authored hull over an α/β/Mach grid — but its `report()` comment says
   "Printed, not pinned: the pins below name the formulas". The bench ran 369 pinned checks as
   written and runs 459 today (`./build/*/tests/test_aerosweep | tail -1`), and pins the fitted
   pair of every opted-in catalog part — two today, not the one `liftbody_4m` — so the complaint
   is narrower than "nothing is
   pinned": the pins check that the code still computes what the formulas say, and **nothing
   pins the polar of a shipped airframe** (fixed since by #1375). Only 6 of 63 aero unit test functions touch fitted
   catalogue numbers, and about ten e2e cases are welded to shipped content.

---

## 2. Regime by regime, what an expert would notice

Grades are mine: **A** = defensible against a knowledgeable reader, **B** = right shape,
wrong or missing detail, **C** = a simplification a reader would call wrong, **D** = absent.

### Slow, small, prop-era aeroplanes — **B**
What works: planform lift with aspect ratio and induced drag (#462/#556), soft stall,
dihedral and mounted incidence, control surfaces that *pay* for their force, trim that
converges and is pinned (`flight/490`, `flight/492`, `flight/454`), static margin quoted
honestly.
What is missing: camber (every section is symmetric, so a "wing" cannot be a nice wing — no
flaps, no washout), roll damping, and any spanwise detail. A naval-aviators reader would
recognise the model instantly and then ask where the twist and the flaps are.

### Big jets — **C**
What works: the energy-honest jet law (#1233 — the fan can no longer push air its fuel never
paid for), the transonic band exists as a *blend* (0.75–1.25, `drag.h:475-476`), wave drag
exists for surfaces, lift slope is Mach-corrected both sides.
What is wrong: no airframe can hold altitude at a sane throttle (#1332: "a 3.6 m/s glide at
lever 0.4" that never stops); wide open it yo-yos 2.5 km and only part throttle makes it fly a
line — lever 0.4 bands 379 m, levers 0.8 and 1.0 band 2220 m and 2656 m (#1236);
`--exhaust-scale` outruns the energy cap (#1234); every jet tops out at ~820 m/s at any altitude
(#1206); an inlet is treated as solid wall by the aero bill (#1207); the drag polar jumps 54%
between level flight and 3° AoA (#1237). And because the hull carries no lift, a "spaceplane" is a wing-borne aircraft with a
big drag brick on it. This regime is the one where our model is currently the least
believable — and it is the regime whose tickets nobody has yet labelled High:
#1206/#1234/#1236/#1332 are Medium, #1207 Low. The open High aero backlog sits in handling
and stability instead (#487, #482, #507, #551, #561, #562, #1237, #716, #399, #403).

### Transonic and supersonic — **B−**
The 2026-11-26 work (#635) is real and shipped: 62 of 85 parts carry supersonic anchors
generated from a Newtonian face integral over each shipped mesh, and `regimeMix` blends them.
The remaining problem is *shape*: a real blunt body's cd **steps** at Mach 1 and ours
**ramps**, and `body_lift` has **no Mach band at all** (#1210, open). #1099's comment puts the
cost of getting this wrong on the record: a blend pinned at its subsonic anchors all the way
to Mach 7 reads Newtonian 0.234 vs authored 0.35 nose-on (1.5× over) and 2.000 vs 1.3 base-on
(1.5× under).

### Spaceplane and reentry — **C**
The atmosphere is good: every air body in the default `ksp_system.json` (6 of 6) authors layer
tables — Kerbin seven US76 levels to 85 km — with real temperature and sound speed; the
real-system files carry 8 layer tables over 11 air bodies, Io/Titan/Triton still exponentials.
The forces at Mach 5+ are not yet a regime: heating is readouts only (#730/#731; heat as a
*mechanic* is parked, #728), there are no structural limits and no max-Q (#554, XL, open),
`body_lift` — the law a lifting body reentries with — goes flat with Mach, and the game has
**no failure mechanic at all** (`tmp/aero/work_order.txt:57`). The rails/atmosphere/ground crossing
itself has a known hole at high warp (#340), and `tmp/aero/work_order.txt:99` is explicit: "#340 goes
before ANY reentry test".

### Near the ground — **B+** but **D** on ground effect
Runways, gear, brakes, crosswind strip behaviour and the deck are among the best-covered
things we have (Stage 0-4 of `runway-wheels2026_11_14` all shipped, #1275 gave Kerbin five
airstrips and Earth twenty airfields). But there is no ground-effect law and no ticket for one
(verified: `--keyword "ground effect"` → 0 hits; the 11-27 review `:525` says "untracked"),
and four of the five newest open High flight bugs (#1290, #1262, #1261, #1258) are about the
deck — the fifth, #1237, is the aero side-bill.

### Rotors, propellers, autorotation, drones — **D**
Nothing. `--keyword rotor` → 0 issues; all 11 case-insensitive `roto` hits in `src/` are
`lastAeroTorque` (7) and `prototype` (4). No momentum-theory law, no propwash, no disk
loading. The only air-breathing law is `jetThrust`, whose mass flow is a duct, not a rotor.

### "Whatever a player stacks" — **C**, and this is the interesting one
This is #1353's question. The laws are shaped around part kinds; the builder lets a player put
anything anywhere. What makes that leaky is not any one law but twelve routes by which a part
silently stops participating in the air at all (`findings/01` §4 — stowed gear, a fully
occluded part credited nothing at all, a collider that is not a convex hull, a zero-lever
control rig, a refused `partAero`, and so on). A part that is invisible to the aero pass is
not simplified, it is *absent*, and no readout says so.

---

## 3. The hole in the middle: which parts are allowed to lift

The framing — *"we added a feature that makes airplanes more realistic and now we're not
applying it"* — is correct in substance and half-wrong in detail. `body_lift` (#1097) shipped
2026-11-22, is live, is tested, and is on exactly one part. #1231 already calls that part a
fixture. So the feature exists and the catalogue does not use it.

### 3.1 Why it was never rolled out is not physics — it is a price rule, and the rule is written down

`src/shipdef.h:558-577`:

> "Default 0: no hull lifts until a family opts in **WITH re-fitted drag anchors**, because
> the part's `drag_side` already bills a crossflow pressure share (`partCd`'s
> `drag_side × (1−c²)` weight) and opting in without re-fitting over-charges pressure."

That gives two arithmetic tests, both already enforced by
`tests/test_aerosweep.cpp:1463 test_the_lifting_body_pair_is_fitted`:

1. **Broadside bill** `drag_cd × drag_side` must sit inside a real flat plate's **1.17–1.28**.
   (If you claim a hull makes lift like a plate at α, it must pay like a plate broadside.)
   Note `drag_cd` is the *global* multiplier (`cli.h:93`, 1.2), so the authored number a
   re-fit moves is `drag_side`, not some per-part cd.
2. **Pair glide** `body_lift / (2·√(drag_side × drag_forward))` must be **≤ 1.05** — the pair
   may not glide better than a flat plate can. Rearranged, that is a legal ceiling:
   `body_lift ≤ 1.05 · 2√(drag_side × drag_forward)`.

Those two numbers now run in the unit suite: `tests/test_aerosweep.cpp`'s
`test_the_lifting_body_pair_is_fitted` reads `res/data/parts.json` and answers both halves per
opted-in def on every `make test`. (`tmp/night14/coverage_math.py` produced the original table;
it stayed in gitignored `tmp/` and has since been retired — the live form is the test named above
and #1214 closed on 2026-12-03 with its tool half promoted to `utils/aero_faceprobe.cpp`. The
output and my reading are
`findings/05-lift-coverage-math.md`.) The headlines:

- Of 74 hull parts — the count as catalogued 2026-12-02, 75 now: **19 inside** the plate band (at 1.20: adapters, engines, ladders, jets,
  `liftbody_4m`), **17 over** (the whole tank family at 1.32 — **3% over** 1.28), **38 under**
  (most at 1.08, capsules at 0.96 — **8–18% under**).
- The **legal ceiling is not the binding constraint** for blunt hulls. A `tank_r1.5h3` may
  carry `body_lift` up to **2.20** before its pair out-glides a flat plate — over 3× what
  `liftbody_4m` carries. Any physically defensible number for a stacked hull is far below
  that.
- **Blunt hulls move least across the band.** Reading the same anchors as pair glide per unit
  `body_lift`: engine −0.5%, `liftbody` 0%, tank −6.1% (0.4767 sub → 0.4476 sup), adapter
  −6.2%; then the other blunt cylinders — decouplers, reaction wheels, batteries, RTGs, mono
  tanks, docking ports — at −10.9% and capsules at −15.1%; the slender and flat ones move
  most, `nose_*` −44%, jets −35%, `kerbal` −26%. **So #1210 does not gate putting lift on
  tanks and adapters**, whose pair glide shifts by ~6%; it gates slender hulls and the
  lifting body at speed.

### 3.2 What the pair rule does not price — measured

Both gates are statements about force **magnitude**. Nothing in the catalogue, the tests or
the first draft of this plan constrains **where** that lift acts — and #1109 says the shipped
hull slope's lever term `d(cp)/dα × F` is *exactly zero* for mount-centred parts, i.e. the
model is blind to the one number that decides whether coverage is flyable.

A probe settles it. Scratch catalogues (`tmp/aero_review/parts_hl04.json`,
`parts_hl065.json`, fed through the game's own `--parts` flag) set `body_lift` on every
non-surface def with **no** drag re-fit — deliberately pair-illegal, to bound the cliff:

```
for cat in none 04 065; do case $cat in none) P="";; *) P="--parts tmp/aero_review/parts_hl$cat.json";; esac
  SDL_VIDEODRIVER=offscreen nice -n 19 ./osp $P --time-accel 1 \
    --startship heavy_asp,res/ships/heavy_asp.json,Kerbin,flying-cruise \
    --sim-steps 400 --drag-log --no-paint 2>/dev/null > tmp/night14/ha_$cat.log; done
```

| airframe (`flying-cruise`) | baseline | every hull `0.40` | every hull `0.65` |
|---|---|---|---|
| `xr2` — 25 rows | `BodyCdA 0.00`, **SM +0.68**, Ld med 2.03, `CpL +3.17..+4.55 m` | `+0.05..0.36`, **SM +0.60..0.61**, Ld med 2.17 | `+0.10..0.62`, **SM +0.56..0.57**, Ld med 2.26 |
| `spaceplane` — 13 rows | `0.00`, SM +0.67..0.68, Ld med 1.95 | `+0.08..0.45`, SM +0.59..0.60, Ld med 2.07 | `+0.14..0.78`, SM +0.54..0.55, Ld med 2.14 |
| `skiff_trim` — 13 rows | `0.00`, SM +0.55, Ld 8.10..8.34 (med 8.15) | `+0.03`, SM **+0.55 unchanged**, Ld med 8.20 | `+0.05..0.06`, SM +0.55, Ld med 8.22 |
| `heavy_asp` — 51-part **unwinged** stack, 6 rows | `CLa 0.00`, **`SM -` (dashed on every row)**, AoA walks 9.9°→**29.5°** | `CLa −8.9..+35.4`, `SM −6.4..+15.6`, AoA→**38.6°** | `CLa −42.4..+57.6`, **`SM −10.9..−0.3` on every row**, AoA→**45.5°** |

Three things to read out of that:

- On a **winged plane at cruise**, the hull's lift contribution is small — `xr2`'s ship-level
  `CLa` median moves +1.7% (137.8 → 140.1) and `skiff_trim`'s SM does not move at all. But
  these airframes are drag-limited at cruise, so the same change buys +11% L/D median on `xr2`
  (2.03 → 2.26) while costing −18% static margin. That trade is the interesting part, and it is
  not the cliff.
- On an **unwinged stack**, coverage is not a tweak: the ship goes from *no answer at all*
  (`CLa 0.00`, `SM -`) to **negative static margin, −10.9 m**, with the AoA excursion growing
  29°→45°. Hull lift's centre of pressure sits *forward* of the airframe's neutral point
  (`CpL` +3.2..+4.6 m on `xr2`), so hull lift **eats** margin.
- With no rate law (§1.3), nothing settles any of it — and hull lift lands where the game's
  only damping mechanism (`ω×r`) is weakest. **Both halves of this bullet failed #1377's
  measurement.** The unwinged stack pulls **−3.7e5 N·m per rad/s** out of its own rotation, and
  covering it makes that *better* (−4.6e5). The `−10.9 m` is a first-moment (static) result, so
  nothing needs settling; it needs not being built.

**So the guard rails have to grow a third one** (§3.6, filed as #1380). The damping law this
paragraph demanded landing *inside* the coverage stage is not needed, and that correction — a
day after this report shipped, by #1377 — is now the single biggest change to the plan.

### 3.3 What actually blocks the rollout, ranked

1. **#1141** (open): a thick hull part bills body lift on the silhouette it shows *now*, so
   below ~25° α it beats a Newtonian plate. The kernel's α-shape is wrong for thick sections.
   A real physics bug and the honest gate on big values. **Decided 2026-12-03** — the kernel
   keeps the instantaneous silhouette, so a thick section's low-α lift goes like α, not α²;
   `docs/aero.md` has the law and `test_aerosweep`'s pair test the enforcement. The ticket
   stays open for the per-family anchor half.
2. **The stability blind spot** (§3.2): no gate anywhere on where hull lift acts. Now
   **#1380**, and R1's first commit.
3. **The pair test asks flat-plate questions of cylinders.** A cylinder's honest broadside is
   not 1.17–1.28; tanks read 1.32 today, i.e. `1.2 × drag_side`. And note a direction
   conflict: #558 says a long thin tank's honest drag is **5–10× smaller** than a plate, and
   #936 notes the tank family authors `drag_forward` 1.0 where the geometrically identical
   fuselage authored 0.1. Push #558 honestly and `drag_side` drops far *below* the plate band —
   which makes the pair test refuse lift for exactly the families we want to opt in (the
   table shows the shape of it: slender `nose_*` get ceilings of 0.77–1.18 while fat cylinders
   get 2.0–2.3). So the band must become a function of **fineness ratio**, derived from the
   same Newtonian/slender blend as #1141 — not "a second clause for round sections". That is
   a test-design decision, not a physics compromise, and it is where skin friction on a
   wetted area belongs too (`findings/02` §3 gap 16: the missing half of #558, and the honest
   reason a plate band is the wrong ruler).
4. **#1109 and #1108** (both open) are two different blindnesses, and coverage work has to fix
   both. #1109: the hull slope fold freezes shadow *and* centroid, so the **flight** slope is
   the slope of frozen geometry — its lever term is exactly zero for mount-centred parts,
   which is everything shipped (the ticket's model reads SM +1.19 shipped against +1.00 true
   at 22°). #1108: the **VAB** cannot price hull lift at all — `buildStability()` walks defs
   and has no silhouette geometry — so the pad reads `CLa 0.0 SM -` where flight reads
   `CLa>0 SM +0.00`.
5. **#1140** (open): nothing checks a *mod's* part's lift/drag pair at load. A part outside the
   catalogue glides 4.7:1 with no wing and no test notices.
6. **~27 pinned-number rows spread over ~40 tickets** move when hull lift changes:
   `findings/02` §5 names `flight/490`, `flight/492`, `flight/1097-a`, `flight/947-a`,
   `flight/1236`, `flight/563`, the benches and `e2e/aoa_polar.py`; `findings/03` lists the
   ten e2e cases welded to shipped content (`flight/490`, `454`, `492`, `485`, `1211`, `1206`,
   `151`, `947-a`, `1097-a`, `1236`), plus #555's margins. `flight/1211:70` pins `0.66 < sm < 0.71` and `flight/1236:152` pins
   `0.66 < sm < 0.73`, so both go red under the §3.2 probe (SM 0.60 at 0.40, 0.56 at 0.65) on
   what is a +1.7% change in the ship's lift slope at cruise (`CLa` 137.8 → 140.1 median).

On point 6, the user's instinct is right and worth stating plainly: **tests are not the
obstacle, they are the ledger.** The bands are the only place the game records what a ship
costs to fly. The mistake would be to widen them until they pass. What makes re-deriving them
cheap instead of painful is (a) the R0 instrument and (b) converting as many bands as possible
from goldens into invariants *before* R1 starts. #1269 already proved that shape on
`flight/947-a` — a sign on every billed row, a depth count below −1.0, a floor at −2.6, with
the reason in the file — and `findings/04` carries the rule: *"Prefer invariants to goldens. A
golden is a number with a hostage."*

### 3.4 Which half of the coverage work is the real win, said honestly

At aircraft cruise the hull's **lift** contribution is a ~2% change in the ship's `CLa`
(§3.2). The **drag re-fit** is the 50–500% one (#558's 5–10×). So if coverage is sold as
"planes get more lift", the numbers do not support that for winged planes — hull lift is what
matters where there are **no wings** (the ascent at max-Q, the lifting body, reentry, unwinged
stacks), and everywhere it matters through the drag half. Note that a 2% lift change still
moves L/D ~11% on a drag-limited airframe, so "small lift" does not mean "small balance
change"; that is exactly why each family commit should name the product it is buying.

### 3.5 Reversible by construction, and cheap to be

The project's own philosophy line is "every realism feature needs a playable default or a
difficulty switch", and coverage is the most balance-changing item in the game. The knob
mechanism already exists and is one scalar: `--exhaust-scale` (`cli.h:91`) is save-scoped
(`save.h:354`), synced onto every ship each tick (`tick.cpp:179`) and exposed on the New Game
sheet (`gameui.cpp:8445` "Exhaust velocity scale (difficulty)"). A `hull_lift_scale` (0 =
wings-only, 1 = derived) is nearly free, makes the rollout reversible per save, gives the
owner an A/B to fly, and *is the revert policy* — otherwise rolling R1 back means reverting
six-plus family commits and 27 band files.

### 3.6 The third gate: a moment ceiling, derived not authored

**Status 2026-12-03: ticketed as #1380; the witness half has landed as a pinned red case,
the guard itself has not.** #1372 and #1369 are its evidence;
it is the gate R1 step 2 should have been (see the amendment at the head of this file). It is
now the first commit of the stage, not a contingency.

**Amended 2026-12-03, later the same day: this is a static-margin ceiling, not a moment
ceiling.** It used to say the two-hull stack's 2045–2097 N·m was the moment the gate would
catch. Running `--hull-lift-scale 0` against scale 1 on the same airframe says otherwise:
the moment barely moves (2023.75 → 2045.05 at α −30, 2061.18 → 2096.63 at α +30 — hull lift
is **1.0–1.7%** of it), while `SideCdA`, `CdA`, `D`, `A` and `FormCp` come back
**bit-identical**. That couple is form drag on the combined silhouette, it is ordinary
physics for stacked bluff bodies, and no `body_lift` ceiling can see it. What hull lift does
govern is the margin: at scale 0 `CLa` is 0 in every row and `SM` **dashes**, and at 1x and
2x `SM` reads the same −0.183333, because the dial scales every term of `LiftSlopeSum` by
one k and cannot move the weighted centre. So the gate's quantity is *where the hull's lift
change sits*, read as SM — and the difficulty dial is explicitly not an escape hatch for a
bad one. The couple stays as fuel; the negative margin is the ignition. Table and method in
the 2026-12-03 comment on #1380.

Add to the pair test, and compute it in the generator from the def's own mesh and mount:

- **Per family:** the `body_lift × lever` contribution to the neutral point ≤ a stated
  fraction of the def's distance from the stack centre. The generator already has the
  geometry, so this is a derived quantity, not a fudge.
- **Per airframe:** an assertion in `test_stability` (which already loads
  `res/data/parts.json`, `skiff.json` and `racer.json`) that each family opt-in moves SM by
  less than a stated amount, and that every opted-in airframe keeps `SM ≥ 0`.

**Amended again 2026-12-03, before a line of it was written: the per-family bullet is
vacuous and the `test_stability` half is blocked.** A lone `liftbody` at level flight reads
`SM = −9.8e-13` m — arithmetically neutral, not nearly stable — because the kernel applies
a hull's lift at its *projected silhouette centroid* (`vehicle.cpp:5356`), which for a
mount-centred hull is the lever-zero. The margin only exists when parts are arranged, so no
per-def quantity can carry it, and the generator has nothing to be told. Writing that guard
would have been verification theater; the bullet is deleted instead.

What is left is one half, and it is now pinned red rather than unbuilt:
`e2e/cases/flight/1380-a-…` (`KNOWN-RED #1380`) sweeps `res/ships/two_hulls.json` and
requires `SM ≥ 0` at level flight, reading −0.183333 m today. The VAB half cannot live in
`test_stability`: `buildStability` walks `def->lift_area` (`src/shipdef.cpp:2584`) and has
no hull term at all, so the readout a builder watches quotes *nothing* for a stack the
flight pass prices at −0.183 m. That is #1108's work — it needs a build-time silhouette —
and `tests/test_stability.cpp::test_a_lifting_hull_is_outside_the_build_readout` pins the
gap, reddening when it closes. Measured there, too: feeding `body_lift` through the surface
law yields `+0.6417` m, the wrong sign, because a hull lifts under a `sinα·cosα` kernel at
its projected centroid, not at its bolt under a lifting-line one. The readout has to be
grown with `bodyLiftSlopePerQ`, or the dash is the lesser lie.

The **airframe half is the binding one.** A per-def ceiling cannot see the case that actually
hurts: `load_parts_catalog` (`src/shipdef.cpp:946`) refuses `body_lift` only *on the same def*
as `lift_area`/`control_area`, so any stack worth worrying about is by construction a
multi-part arrangement the loader never looks at. Two hulls the palette sells today
(`liftbody_4m` + `liftbody_2m`, 196 kg, now committed as `res/ships/two_hulls.json`) read
`SM −0.183` at α 0 with every hull term on — where the single hull they are built from is
−9.8e-13 there — and nothing polices it. Their 2045–2097 N·m at ±30° is real too, but per
the amendment above it is a form-drag couple, not this gate's quantity.

---

## 4. What this project already decided, so we do not re-decide it

From `findings/04-prior-direction.md`. These are quotes, not paraphrases, and they bind.

**Do not:**
- **#1097**: "**Do NOT unify all lift onto the silhouette.**" Two laws stay — circulation lift
  for surfaces, pressure/form force for bodies. A plan that makes hull lift *replace* wing
  lift is refused on the record.
- **#1099**: "**Do NOT build yet**" on the hypersonic regime, until the cost is measured. It is
  now measured (`findings/04` §3 item 1); the gate is unlocked, not the answer given.
- **#929**: no made-up atmospheric gradient. The soft top stays as it is unless a real profile
  is authored.
- **#473**: "this is NOT a rim problem" — a specific misdiagnosis the project already rejected.
- **hull-drag §5 / #936**: a coefficient retune is the wrong lever. "Layer #936 on top of #945
  and the mean drops 0.438 → 0.366 (CdA 28.9 m²): two corrections for one error." (Note: the
  retune never got a commit; the draft survives in `tmp/keep936/`.)
- **work_order `:42`**: "Control surfaces: DEFLECTION ONLY, and they pay. No alpha term and no
  surface pitching moment ⇒ ALPHA = 0 is the ONLY pitch equilibrium for symmetric parts." Any
  camber work must say what it does to that sentence.
- **work_order `:14`**: a recorded owner decision — **no VAB gating** for new airplane parts.
  So the answer to "is this build flyable" is a *readout*, never a refusal.

**The owner's stated philosophy** (`tmp/aero/atmosphere_flight_roadmap.txt:31-40`, restated across all
four plans):
- "Fix the measurement before the fidelity."
- "Prefer laws that fall out of geometry and physics over per-part fudges."
- "Every realism feature needs a playable default or a difficulty switch."
- atmo_roadmap `:46-48`: "An expert forgives a simplification that is *named*."
- roadmap closing note `:1021-1022`: "The highest-leverage change is not a new force law. It
  is 0.1 plus 0.2: one honest stability readout and a bench that can prove it."

The last one is why the plan below starts with measurement rather than with the lift opt-in.
It is also, I think, the sentence this project has said most often and acted on least: #655
closed "shallow" with a bench whose polar is printed rather than pinned — it checks the laws,
not what a shipped airframe costs to fly — and roadmap 0.1 is still unfinished five weeks
later.

**Where these rules live, because it matters.** Every written aero programme plan this project
has — `tmp/aero/atmosphere_flight_roadmap.txt` (1026 lines), its companion
`atmosphere_and_flight_model.txt`, `tmp/aero/work_order.txt` (the 2026-11-09 short edition,
144 lines) and the archived work-order editions — sits in **gitignored `tmp/aero/`**. A fresh
clone keeps only the dated `reports/` snapshots that happen to quote pieces of them, so the
living versions — and the ordering they carry — are not in the repository at all. `git grep -l
"no VAB gating"` returns nothing today. So the quotes above bind by conversation, not by the
tree: same disease as #1214 ("the cd numbers we pin are measured by a tool that lives in
gitignored `tmp/`"), and the same cheap cure — the doctrine and the probes both belong under
version control. R0 should copy the aero-relevant lines of `tmp/aero/work_order.txt` into
`QWEN.md` or `docs/` alongside promoting the probes. Filed as **#1354**.

---

## 5. The staged plan

Numbering is new (R0-R9); §5.10 maps it to the four on-file systems — including the items this
plan deliberately leaves unclaimed — so the intent is a replacement rather than a fifth
parallel plan. It is a proposal, not a done mapping: anyone accepting it should close or refile
the on-file items it moves *in the same sitting*, or this becomes wallpaper
(`findings/02` already warns about that). Each stage lists **entry** and a **binary exit**,
because without those, aero work in this project tends to be declared finished when the law
lands and the numbers are still unrestated.

### R0 — Make a law change measurable, and land something flyable *(capped: three commits)*

**Status 2026-12-03: landed, and the cap held.** The stale hand-copied cd anchors are gone
(`grep -c "catalogue's numbers" tests/test_drag.cpp` → 0), the face-integral probe is
`utils/aero_faceprobe.cpp` / `make aero-faceprobe`, the wind tunnel is a CLI
(`--aero-sweep`, since extended with a `rate_ask` axis by #1377), the chined lifting body is a
palette part in two sizes, and the shipped polars are pinned (#1375). Two of the folded items
did not land: the per-part force dump that names the law **or** one of the twelve exclusion
reasons, which rides #1353; and `coverage_math.py`, which stayed in `tmp/` and has now been
retired rather than promoted — its pair arithmetic is what
`test_aerosweep::test_the_lifting_body_pair_is_fitted` answers per def on every `make test`, so
promoting the script would have added a second place to be wrong. #1354 closed on 2026-12-03:
the binding rules now live in `docs/aero.md`.

The goal is not a new force. It is that a change to a force produces a diff someone reads and
a band someone re-derives instead of widens. **Capped deliberately**: this project's record is
that measurement stages stall (#655 closed shallow, roadmap 0.1 unfinished, #1205 still open),
so the cap plus one flyable artefact is what keeps this from becoming tooling folklore.

1. **Fix the stale anchors and the tool provenance.** `test_drag.cpp:4156-4157` swears its
   hand-copied numbers "are the catalogue's numbers" while using profile cd **0.03** against a
   shipped wing def of **0.010** — 3×, stale since `a18b0d96` (2026-11-01) — while
   `test_aerosweep.cpp:139-146` already uses 0.01. Two rigs disagree about what a shipped wing
   costs and both are green. Have the test *read the catalogue* or delete the claim. Close
   #1214 in the same breath: the cd numbers we pin are measured by tools that live in
   gitignored `tmp/`, so promote the face-integral probe and `coverage_math.py` into `utils/`.
   A new polar pin that inherits the same unstamped provenance fixes nothing. Same commit
   promotes the *doctrine* (#1354): §4's binding rules live in gitignored `tmp/aero/`, so the
   aero-relevant lines move into `QWEN.md` or `docs/`.
2. **A wind tunnel over the shipped catalogue, as a CLI.** `--aero-sweep --ship
   res/ships/xr2.json --alpha -6,0,4,8,12 --mach 0.3,0.9,1.5` printing a polar to a file, no
   harness. This is the one prior recommendation `findings/04` records as *never contradicted*
   (the 11-27 review's own reflection, `:612-614`); it is the cheap re-derivation tool for the
   27 pinned rows; and it is the only aero instrument a player or modder could ever use. Unit
   pins help the developer; this helps everyone else.
3. **Land #1231 inside R0.** `tmp/night14/gen_hull.py` already emits a flat-bottomed chined
   lifting-body hull (4.0 × 2.2 × 0.6 m, watertight, 174 kg at 40 kg/m³) and a half-scale
   sibling; chined/flat-bottomed is what a lifting body *is*. Making it a real palette part
   means the first shipped artefact of this programme is something you can fly, and it moves
   the affected bands once instead of twice.

Then, as R0's follow-up, **pin the shipped-airframe polar** — skiff, xr2, `heavy_asp`, the new
chined hull — but pin **one number per airframe at its design point plus monotonicity and
ceiling invariants across the grid**, not 70 ranged rows. A grid of ranges is next year's
hostage (risk §8.3). Cheap: the whole aero unit trio runs in under 30 ms; `make test` is
19.3 s warm.

Folded in because they are cheap and load-bearing: **q and max-Q on the ship row** (q is a
recorder channel `recorder.h:359`, printed on `[ascent]` `tick.cpp:869` (needs
`--ascent-log`) and per part on `[surface]` `tick.cpp:1726` — never as a ship number, never as
a peak); a **per-part force dump** (the vectors are already built at 12 `lastForceVecs` sites,
consumed only by the on-screen arrows and dropped; `OSP_SHIP_DUMP` prints areas and arms but
no forces); and **naming the twelve silent exclusions in a readout** (`findings/01` §4) — if a
part is not in the aero pass, the VAB Aero row and `[drag]` should say why. That last item is
#1353's most actionable half.

*Exit (binary):*
- Editing the `wing` def's `drag_forward` 0.010 → 0.012 makes `make test` exit **non-zero**,
  and `grep -c "catalogue's numbers" tests/test_drag.cpp` returns **0**.
- `./osp --aero-sweep …` writes a polar file for a shipped hull with no harness, and the probes
  it uses live in `utils/` — nothing pinned is measured out of `tmp/`.
- `./osp … --drag-log | grep '^\[drag\]'` → **every** row carries ship-level air-relative
  `q=`, and a final row carries `qpeak=`.
- One flag prints one row per part per tick with `F`, `arm`, and the **law name** (or one of
  the twelve exclusion reasons); the xr2 repro prints ≥27 such rows. **Met 2026-12-03
  (4871fdd4):** `--force-log` prints 45 named force rows plus 1 no-row row per tick geared, and
  42 + 4 with the gear stowed — all 15 of `xr2`'s defs accounted for under every header, which
  is what the ≥ in that criterion was reaching for (27 is the part count, not the row count).
  `flight/1353-a` gates it.
- A hull the owner can buy and fly exists in the palette (no longer `liftbody_4m`'s flat
  plate), and `make test-parts` reproduces its anchors.
- `git grep -l "no VAB gating"` and `git grep -l "DEFLECTION ONLY"` both hit a **live guidance
  file** (`QWEN.md` or `docs/`), not a dated snapshot. Today the first returns nothing at all,
  and the second hits only `reports/aero_worklog_2026_11_01.txt`. Closes #1354.

### R1 — Close the lift-coverage hole, family by family, **with the moment bound inside it**

Entry: R0 done — specifically the polar pin and the sweep CLI. Do not start without them;
re-deriving ~27 pinned rows by hand is how a good change becomes a week of pain. **Met
2026-12-03:** #1375 pinned the shipped polars and `--aero-sweep` is a CLI, so this stage's
entry condition no longer blocks.

One on-file dependency is being waived, so state it: roadmap 2.9 — what R1 replaces — declares
"**Depends: 2.3, 2.4**" (`tmp/aero/atmosphere_flight_roadmap.txt:478`). 2.4 (#635) largely landed; 2.3
(#633, Mach-dependent `cl_max`/stall) is open and sits at R4. R1 goes ahead **blunt-only**
because a blunt hull's Mach-dependent stall is not what the pair test prices, and #1141's
α-shape is pulled into step 1 to cover the part of 2.3/2.6 that a hull actually needs. If we
ever want a *lifting* hull to stall correctly at speed, 2.3 moves up rather than staying at R4.

Order inside the stage:

1. **#1141 first.** The `sinα·cosα` kernel is right for a plate and over-bills thick sections
   below ~25°. Decide what a thick hull's α-shape is (Newtonian-blended, or
   silhouette-width-corrected) and land it on `liftbody_4m` plus the pair test. The physics
   gate; every later value depends on it.
   **Decided 2026-12-03, and it is neither option offered here:** the kernel bills
   `visible` — the silhouette the part shows *this instant* — so a thick section's low-alpha
   hull lift goes like α, not α². The fineness variable the blend would have had to carry is
   now a measured per-def number, printed by `make aero-faceprobe` (`aero_faceprobe --part NAME`)
   as the `fwd` (flow → −Z, α 0) and `side` (flow → −X, α 90) `proj` silhouette columns. Across
   the 85 defs that carry a mesh `fwd/side` runs **0.050** (`ladder`: 0.04 m² head-on, 0.80
   broadside) to **6.24** (the r1.5-and-up discs — `nose_cap`, `mono_tank_r1.5`,
   `decoupler_r1.5`; the shipped `liftbody_4m` sits at 1.98 / 1.32 = 1.50), which is
   why no single plate coefficient prices both. Re-billing on the broadside was the other
   candidate and is the worse one: it would move each part's bill by `side/fwd`, from 0.16 on the
   discs to **20 on a ladder** — the biggest lift bills would land on the thinnest parts, which
   carry the longest lever.
   *(Corrected 2026-12-03 after review: this paragraph read 0.20 → 4.87 with "3.3×", figures that
   do not reproduce, and printed no command beside them — the failure mode §4.2 names.)*
   `docs/aero.md` carries the law; `test_aerosweep`'s pair test carries the enforcement. The
   issue stays open for its other half — the per-family anchor.
2. **A bound on the moment, not a damping law — before family #1.** This step is what the
   amendment at the head of this file is about, and #1377 is what killed it. As written it
   claimed the game has no `−k·ω` term, that hull lift lands where the damping is weakest, and
   that a geometry-derived damping law must therefore precede the tank family. Both halves
   fail. The unwinged `heavy_asp` stack already pulls **−3.7e5 N·m per rad/s** out of its own
   rotation with no lifting surface anywhere, because the per-part drag blend reads each part's
   *local* flow: damping is a **second** moment of the distribution (`∝ Σ cdA·x²`) while static
   margin is the **first** (`∝ Σ clA·x`) — the one that cancels when lift is spread fore and
   aft. Covering that stack makes damping *better* (−4.6e5) and SM worse at the same instant.
   So there is no law to author, and §3.2's SM **−10.9 m** cliff is a static-sign problem.
   What is missing is a bound, in two places:
   - **§3.6's ceiling, as a gate** — unbuilt, and now ticketed (#1380). It is not a damping patch;
     it is the only thing in R1 that speaks to the static sign at all, since the L/D pair gate
     cannot see stability.
   - **the hull-lift kernel's own pump.** `bodyLiftForce`'s `sinα·cosα` slope inverts past its
     45° peak and the law has no stall shape, so the hull's damping share turns *positive* —
     energy into the rotation — past ~60° alpha (+1.76e4 at 80° on the naive stack). Shipped
     form-drag damping still wins there, so the net stays damping; the open question is whether
     the kernel should be pump-free by construction, and where. The surfaces' version of the same
     pump is already pinned in `tests/test_aerosweep.cpp::test_rate_column`.
     *Restated 2026-12-03: that "+1.76e4 on the naive stack" sat in a scratch catalogue the
     repo cannot rebuild, so it was a number waiting to be quoted wrong.* Re-derived with the
     recipe now written into `e2e/cases/flight/1380-b-…` (70 of 86 defs at `body_lift` 0.65,
     `heavy_asp`, `--hull-lift-scale` 0/1/2, differenced per unit of scale): the hull's share
     of `dtauP/drate` is **−5.65e4 at α 0, −2.73e4 at 45°, −2.3e3 at 60°, +1.14e4 at 80°** —
     so the pump is real, and it crosses **between 60° and 80°**, not at 60°. The net at 80°
     is still damping (−2.61e5), by a factor of 23.
   And nothing quotes or gates **net** damping today: `SM` has a column and a band,
   `dtauP/drate` had neither until `--sweep-rate` landed. So the exit criterion below needs a
   companion, not a new force. **Landed 2026-12-03 as
   `e2e/cases/flight/1380-b-…`:** on `res/ships/two_hulls.json` — the repo's first two-hull
   stack, not its first lifting arrangement (`res/ships/liftbody.json` has been committed since
   #1097; a lone hull's own hull terms sit at their lever-zero) — `dtauP/drate` is negative at
   every attitude from 0° to 80°
   (−134.1 level, −27.2 broadside) and weakens monotonically. Mutation-checked by dropping
   `glm::cross(w, r)` from `localFlow`, which reddens five of its checks. On the same method
   a lone hull contributes **nothing** (−0.0 at every attitude and every scale), so the brake
   is the arrangement's second moment, like the margin is the arrangement's first. Nothing
   may be authored per-part to get there — #625's warning about drive-by anchors still
   holds, and the geometry already answers it.
3. **`hull_lift_scale` (§3.5) before family #1.** The revert policy comes first, not last.
   **Landed as #1378** — `--hull-lift-scale 0..3`, save-scoped, New Game sheet, spent once at
   `vehicle.cpp`'s `blift` so the force and the `CLa`/`SM` contribution turn together. One
   consequence of it was documented with figures that had never been measured and is now pinned
   instead: the merge into the slope sum is affine, so on a hull that *also* carries surfaces
   the margin walks while on a hull-only bench it does not
   (`test_hull_lift_dial_walks_the_margin_with_surfaces`).
4. **Opt in the families that read as lifting sections, with derived values, in this order:**
   boxy/probe parts (`rcs_box`, `cargo`, batteries, probe cores) → adapters → engines → tanks.
   Round cylinders go last and with the smallest values, because a bare circular cylinder has
   almost no circulation lift; what lifts in a stacked cylinder row is the *stack's* chines,
   and the silhouette credit already gives us that per part (`vis = aeroSilPartVis[i]`, the
   #945 union credit — a stack does not double-bill).

   *Attempted 2026-12-03 and the ordering is wrong — findings/06.* "Derived values" has no
   instrument behind it yet. The face probe gained a signed low-alpha lift slope (its own
   `ahat`, over the pass's `visible`, bias kept off the slope so #1369's α=0 normal force is
   not charged as lift), and over the 75 hull defs **64 slopes are negative** — median −1.525,
   `engine`/`adapter`/`nuclear`/`jet` at −1.982, `battery`/`mono_tank`/`decoupler` at −1.915,
   `rcs_box` −1.525, `cargo` −1.508. The sign tracks the *front face*: all 57 flat-fronted defs
   (Newtonian Cd head-on > 1.9) are negative and all 9 pointed ones (Cd < 0.5) are positive
   (+1.712 gear, +1.576 `nose_cone_r1h3`, +1.268 capsules). That is the tilt of the face the
   union already bills as `drag_forward`; opt a blunt family in at its own fit and it pays for
   its cap twice, once as drag and once as down-lift. Even the shipped `liftbody_4m` measures
   −0.504 against its authored +0.65 — which is fine, because 0.65 was never mesh-derived; it
   was solved as a pair (#1107). So: **noses, not boxes**, are the families whose meshes argue
   they lift, and the boxy family's refusal gets a named reason in the generator ledger rather
   than silence.
5b. **The instrument step 4 lacks, now named — #1383.** The pair ceiling prices nothing — it
   scales with `sqrt(cdSide × cdForward)`, so it is *widest* for the bluntest parts (2.310 for
   `rcs_box`, 2.202 for `cargo` and `tank_r1.5h3`) and tightest for the pointed ones (0.772
   `nose_cone_r1h3`, 1.111 `capsule`); the gate asks only "does this glide better than a
   plate", and a brick has an enormous allowance. What is missing is one **subsonic
   fineness-ratio law**: `cl_alpha` for the lift half here, and the same function for the drag
   pair in step 5. The probe's integral is supersonic-only — it authored the 62 `*_sup` sets —
   and the subsonic anchors beside them are hand-authored. One instrument answers both halves,
   and §5's insistence that they land in one commit is exactly why it comes first.

   *Measured the same day, and the premise half-survives — findings/09 (corrected the same day).*
   The instrument landed in `utils/` (`aero_fineness.py`, `aero_who_pays.py`, plus a `shape lr`
   column on the face probe). On the lift side it does not deliver: 6 of the 9 defs whose own mesh
   reads as lifting are **gate-bound** — `nose_cone_r1h3` proves +1.576 per rad against a ceiling
   of 0.772, the capsules +1.268 against 1.111 — so a derived `body_lift` there is set by the gate,
   not by the derivation. On the drag side my first read ("second-order: the families that own the
   bill do not span fineness, the families that span it bill nothing") was a four-ship artifact and
   is withdrawn: hammering one family's `drag_*` at a time (×20, differenced on `CdA` **and** on
   `SideCdA`) gives `fuel_tank` 96.7% of tanker's head-on bill, 92.0% of ranger's, 64.2% of
   central_radial's, 52.9% of heavy_two's — and where the union does shadow it (`heavy_asp`, where
   an equal-radius decoupler heads each stage; `xr2`, inside the fuselage) it owns **58–77% of the
   #947 crossflow force**, which at α 8 is 58% the size of the axial bill. What survives is the
   narrow version: for a stack whose leading ring is a fixed-lr puck (decoupler 78.8% + adapter
   19.4% head-on, 0.4% of crossflow) an lr law buys almost nothing head-on, and the crossflow term
   already bills length geometrically — so an lr law must not charge length twice. `decoupler`
   itself spans lr 0.12..5.00 catalogue-wide (`decoupler_radial` against the pucks, all four defs
   sharing one 1.10/0.90 pair), so "one lr per family" was wrong as written too.
5. **Re-fit the drag pair in the same commit as the lift, never after.** The generator already
   has the machinery: the Newtonian face-integral probe that authored the 62 `drag_*_sup` sets.
   The band becomes a **fineness-ratio** function built from step 1's blend, not a widened
   flat-plate band (§3.3 item 3). Land #558 and #936 here, or explicitly right after, because
   otherwise step 5 and #558 get merged pointing opposite directions and one of them gets
   reverted — which is literally the "two corrections for one error" failure quoted from
   hull-drag §5. And say, in each commit, which product that family buys: at cruise the lift
   contribution is ~2% while the drag re-fit is the 50–500% one (§3.4).

   *Amended 2026-12-03:* this step is where the family opt-ins were going to land, and the
   measurement in step 4's amendment says it cannot start either — "the Newtonian
   face-integral probe that authored the 62 `drag_*_sup` sets" is a **supersonic** instrument,
   and the pair that prices a family's glide lives at subsonic cruise (`liftbody`'s 0.1 / 1.0
   subsonic anchors are authored by hand, not measured). The fineness-ratio band this step
   asks for is the same missing law step 4 asks for, seen from the drag side; findings/06
   names it once instead of twice.
6. **Land #1108/#1109 with the coverage, not after**: the VAB must price hull lift, and the
   hull slope fold must stop freezing shadow and centroid. Shipping hull lift that the build
   screen still reports as zero is the kind of unnamed simplification the project says it will
   not do.

   *Attempted 2026-12-03, and this step does not cost a coefficient.* Its own recipe, taken
   literally — `bodyLiftSlopePerQ` (flight's kernel), `visible` from `mesh_min/mesh_max` facing
   unit-nose, lever `(mesh_min+mesh_max)/2`, `drag_cd` 1.2 — reads `two_hulls: slope 2.3400
   m2/rad, margin +0.1467 m` where flight reads `CLa 1.54436296, SM -0.183333 m`. **Stable on
   the pad, diverging in the air.** No coefficient fixes either half of the pad's geometry:
   - `liftbody.json` and `two_hulls.json` print the **same** `A= 1.97995309` and the **same**
     `CLa`, because the 2 m hull sits aft at touching distance — 1.10 + 0.55 = 1.65 m — and
     lies entirely inside the 4 m hull's shadow, so its `aeroSilPartVis` is 0. The area is a
     property of the arrangement, not of a def.
   - the entire margin is then mass: 21.78 kg is exactly 1/9 of the 196.02 kg stack and sits
     1.65 m down the axis, so the COM travels 1.65/9 = **0.183333 m** — which is the margin,
     with no lift term behind it at all.
   Per-def numbers cannot say either thing: the boxes sum to 3.00 m² (51% high) and the probe's
   own per-def silhouettes to 2.4750 (25% high). The prerequisite is the pass's **union
   partition evaluated at build time** — #945's machinery on a pose with no atmosphere — which
   is the same missing term family as #1109's `d(visible)/dα`. #1108 is relabelled Size/L for
   it, and `tests/test_stability.cpp`'s hull case carries both mutants plus the two sweeps and
   the probe command that re-derive every figure here, so the attempt is not repeated blind.

   *Landed the same day, and the diagnosis was the expensive part.* The pad now runs the flight
   pass's own chain on the solved poses — `flowPlane`, `projectPartHull`, `silhouetteBill`,
   `bodyLiftSlopePerQ` — and answers `two_hulls: CLa 1.544399550, SM -0.183333333` against
   flight's `1.54436296 / -0.183333333`; the margin agrees to nine digits and the 2.4e-5 slope
   gap is the vertex source (`.obj` corners vs Bullet's hull of assimp's float copy), not a
   second law. What made it cheap was noticing that `projectHull` convex-hulls the **projected**
   points, so the pad needs only the def's corner list, which `scanMeshGeom` already walks:
   74 defs, 5,374 distinct corners, ~126 KB. Three rules the mutants proved, all worth keeping
   in front of anyone who touches this again — the union and never per-def areas (a per-def fold
   reads SM **+0.1467 restoring** where the air says −0.183333 diverging), support along the
   flow is mount **plus furthest corner** (mount station alone flips the same margin to
   −0.048611), and the lift leans on the silhouette centroid, not the bolt (a bolt lever answers
   SM exactly 0.000000 for a hull mounted at incidence, where the centroid lever reads
   +0.001044). Pins: `tests/test_stability.cpp` (five cases, four mutants killed),
   `e2e/cases/vab/1108-a-…` for the readout, `docs/aero.md` for the law.
7. **Then #1140**: the pair check *and* the moment check run at load on any def, not only on
   the shipped catalogue, so a mod part can neither glide 4.7:1 with no wing nor be statically
   unstable.

Bounding the work: **6–8 family commits**, each with its own polar diff, its own SM and L/D
deltas on `skiff_trim`/`xr2`/`heavy_asp` in the commit body, and its own band re-derivations
with the reason in the case file. This is the largest stage by touched files and the most
boring to review; say so and bound it rather than discovering it late.

*Exit (binary):*
- A unit test asserts that for all **75** hull defs (74 when this was written) either
  `body_lift > 0` and `make test-parts` reproduces it, or the generator carries a reason string
  naming the refusing ticket. It prints `75/75`.
  **Met 2026-12-03, on the second half:** `BODY_LIFT_REFUSAL` in `utils/art/gen_parts.py` is
  the ledger — 27 family rows, each naming the ticket that owes that family a number, with the
  measured slope and the pair ceiling in the string — and `make test-parts` prints
  `body_lift ledger: 75/75 hull defs accounted -- 2 opted in, 73 refused with a named reason`.
  `--body-lift-ledger` prints the rows. It goes red two ways: a hull family with neither a
  value nor a reason (mutation: delete the `cargo` row → `74/75`, names `cargo`), and a family
  row whose type stops matching a part (the same dead-key guard the drag tables carry). The
  `75` is `parts.json`'s own count of defs with no `lift_area` and no `control_area`, so the
  criterion's 74/75 drift is answered by counting instead of by a comment.
- `./osp --startship xr2,… --sim-steps 1500 --drag-log` → `min|BodyCdA| ≥ 0.05 m²` and
  `max ≥ 0.15 m²` over all 25 rows, pinned in a named new `flight/` case.
- `./osp --startship heavy_asp,… --sim-steps 400 --drag-log` → **`SM` non-dashed and ≥ 0 on
  every row**, and AoA stays under 15° for the whole run. Reference points measured above:
  baseline `SM -` with AoA→29.5°; naive all-hull `0.65` → `SM −10.9..−0.3`, AoA→45.5°.
- **And its companion, added by #1377:** on the same airframe swept with `--sweep-rate=-0.2,0.2`,
  `dtauP/drate` stays **≤ 0** — net damping, not net pump — on every row the family opt-in can
  reach. If the pump band is to be entered deliberately, it gets named in the case file with its
  alpha floor, not discovered in a flight log. `SM` alone cannot see this: it is the first
  moment, and the damping is the second.
- With `hull_lift_scale=0`, every aero number equals today's.

### R2 — Handling authority: is it flyable, and is the player told

The plan changes lift and stability and must not assume the surfaces can hold the result. This
theme's backlog is entirely open and touches no other stage: #588 (longer wings halved roll
response; nothing quotes roll authority), #566 (ailerons at the root are worth ~7%), #509 (a
mis-oriented mount delivers a sixth of its apparent authority, silently), #603 (command and
trim spend the same travel), #658 (a switched-off surface still flies the hull through its
trim), #1136 (a winged hull turns itself upside down at 40 m/s on a capsule's 100 N·m),
#1240/#1242/#1325 (the air holds a dive the plane cannot), #501 (no yaw margin; a fin reads as
zero stability), #500 (SM in metres is not comparable between airframes). Plus the still-open
deadbeat half of #1219 — `killRotDemand` has no braking curve; the hinge *rate* limit itself
shipped (`hingeSlew`, default 600°/s, `d581b80b`) and the 2400°/s that ticket quotes is the
pre-fix probe.

Because of `tmp/aero/work_order.txt:14` ("no VAB gating"), the deliverable is a **readout**: available
authority versus required authority at the design q, in the VAB and in the log.

*Exit (binary):* a `[drag]` (or new `[auth]`) column reports authority-required and
authority-available for `xr2` and `spaceplane`; an `flight/1136`-class upset is reproducible
and the readout predicts it before the flight; roll response is quoted as a number for a named
reference input, so "#588: nothing quotes it" is false after this.

### R3 — Camber, and post-stall monotonicity *(an authoring stage, not a regime)*

Camber as a **part feature** with real consequences (flaps: more camber, more lift, more
induced drag, lower effective stall angle) — and it must answer `tmp/aero/work_order.txt:42`'s "ALPHA =
0 is the ONLY pitch equilibrium for symmetric parts" out loud. Alongside it, roadmap 2.6's
monotone post-stall half (#487): today's linear droop to nothing at 2×stall is what makes
#487's self-feeding tumble possible. Sweep and taper belong here too — swept wings are the
geometry of the jet regime this quest names, and the mount system cannot author one at all
(`drag.h:746`: "rolls a chord but cannot sweep it in plan view").

*Exit (binary):* a shipped part with camber whose L/D and trim change as authored, pinned by a
case; a post-stall polar that is monotone past peak *by construction* (a property test across
the sweep grid, not a spot check); a swept wing can be authored and its lift slope reads lower
than the unswept equivalent.

### R4 — One Mach band, edited once: #633 + #1210 + `body_lift`'s missing band

`regimeMix` is written **once**, so `liftSlopeMach`, `waveCd` and the #635 cd anchors cannot
unshare the 0.75–1.25 band (`drag.h:475-479`). Mach-dependent `CL_max` (#633: our wing's peak
lift grows with Mach and its stall angle never moves — the most obvious expert "that's wrong")
and the join's shape (#1210) are the same edit seen from two sides; splitting them means
changing one blend twice and pinning it twice.

`findings/05`'s regime table says which hulls this matters for: engines −0.5%, tanks and
adapters ~−6%, the other blunt cylinders −10.9%, capsules −15.1%, slender/flat −25.6..−44%. So
do the slender and plate cases here, and leave blunt hulls as they are until #1210's
step-vs-ramp question is answered with a measurement.

*Exit (binary):* `--aero-sweep --mach 1.05` on `capsule_r0.5h1.5` gives cd within **15%** of
Newtonian nose-on 0.234 and base-on 2.000; `body_lift` at Mach 4 equals the
`liftSlopeMach`/Ackeret-consistent value within **20%** (today it is unchanged from subsonic);
`CL_max` peaks between M 0.75 and 0.9 and falls after it, and `test_drag.cpp:2071-2076`'s pin
pair — "**documented simplification: the section stalls at the same ANGLE at every Mach**",
with the peak and the droop scaling by the Prandtl-Glauer factor — is **replaced**, not
widened, pinning the peak's Mach as well as its value; the step-vs-ramp decision is recorded in
#1210 with the sweep table attached.
### R5 — Make big jets actually fly

Moved up from behind reentry. This is the regime the owner named ("big jets"), it is graded
**C**, and its tickets are unblocked with measured numbers: #1207 (an inlet billed as solid
wall), #1236 (yo-yo 2.5 km), #1332 (cannot hold altitude at a sane throttle), #1237 (the drag
polar jumps 54% between level flight and 3°), #1234 (`--exhaust-scale` outruns the energy cap).
R1's hull lift and damping help here for free: a hull that lifts and damps is a much better jet
airframe than a drag brick.

*Exit (binary):* `flight/1236`'s mean-drop CHECK —
`500 < mean(alt|150≤t<200) − mean(alt|350≤t<401) < 950`, i.e. "it glides" — becomes a hold at
lever 0.4 (`|mean difference| ≤ 100 m` over the same windows). That is the pin the case itself
names as the one that goes red first if #1332 ever decides the XR-2 should loiter, and it is the
only pin in that file this stage is allowed to touch: the swing pins (band `< 450` at t≥300,
measured 382 m; band `> 600` at t=60..120) and the AoA pin (2.4..3.3 deg) stay exactly as they
are, so "it settles" cannot quietly become the excuse for "it glides". Alongside it: after
#1207, `flight/1206:84`'s `all(d["jetA"] == 0.0)` becomes `jetA > 0` on the settled rows for an
inlet-mounted engine, and #1332's open *decision* — a 0.35 m² mouth at 40% answers 30.1 kN at
2.97 km against ~39.3 kN of weight, so the hull trades height for speed all the way down;
levers 0.5/0.6/0.7 tumble rather than climb — is closed in the tracker with mouth area, hull
drag (`Cd 0.44 × 5.6 m²`) or the shipped expectation chosen in writing.

### R6 — Ground effect and the near-deck regime

Its own small stage, not a rotorcraft footnote. This report's §2 says four of the five newest
open High flight bugs are about the deck, and `findings/02` §3 gap 3 names ground effect as the
missing explanation candidate for the roll-on-take-off behaviour #1290 had to attribute to
crosswind alone. Roadmap 2.10 sized it [M]. A height-in-chords lift multiplier plus the
matching induced term comes off geometry the code already has. This is also where the
**vertical** aero centre starts to matter (`findings/02` §3 gap 14: `CpL`/`SideCp` only give
fore-aft, and the deck/gear-load cluster needs up-down).

*Exit (binary):* a case in the `flying-low` bed shows lift and induced drag moving with height
in chords and returning to free-air values above ~2 chords; #1290's explanation is re-visited
with the new term available.

### R7 — Reentry and the hypersonic regime *(#1099's gate; #554 loads; heat)*

Entry: R4's measurement satisfies #1099's "Do NOT build yet" (the cost is on the record, not a
guess), **and** #340 is fixed (`tmp/aero/work_order.txt:99`: "#340 goes before ANY reentry test"),
**and** someone has answered how the game states a limit at all — today it has no failure
mechanic (`tmp/aero/work_order.txt:57`).

The parked option from #1097's first comment is now on the table in its own words — two
paragraphs spliced with an ellipsis, so each half as written: "Newtonian face integral: sum -2q
(vhat.n)^2 n over hull convex faces with vhat.n < 0." and "keep the Newtonian integral in
reserve for when reentry Mach makes the regime blunt-dominated." That is the physically right
law for blunt bodies at Mach 5+, and it is the same machinery the generator already uses to
author anchors. Alongside it: max-Q and per-part load limits (#554, XL), then heat as a
*mechanic* — which #728 parks deliberately, and whose fairness law is already written: "NO
hidden red bar" (`tmp/aero/work_order.txt:58`), and "Thermal destruction as a default. Heat should be a
design problem first; destruction is a difficulty option" (roadmap `:961-962`).

*Exit (binary):* a case where a hull crosses the air top at warp N agrees with the same pass at
warp 1 to within 1% on summed aero force (only true after #340); the recorder reports `qpeak`
per flight; a per-part `|F|`-versus-rating refusal appears at load; with the difficulty switch
off, a case proves **no part is lost**.

### R8 — Rotorcraft, propellers, drones *(last, and its own programme)*

Momentum theory (disk loading, `T = 2ρA v_i²`-class), propwash over a wing, autorotation, hover
stability. Needs R6, and needs gusts/unsteady air (`findings/02` §3 gap 9 — #1242's limit cycle is
being chased in a world with no unsteadiness). This is a programme, not a ticket; it is listed
so it is not forgotten and so nobody builds a helicopter out of the current laws and calls it a
bug. Note that the roadmap's "DELIBERATELY DEFERRED" list mentions no rotor or prop, so it is
not the precedent here — DESIGN.md `:33` future work and review P3.11 (props/balloons as their
own design passes) are, and `findings/02` §3.4/§3.5 record zero tickets.

*Exit (binary):* either a written design pass answering disk loading, propwash, autorotation and
hover stability and their relation to ground effect, or a rotor part holding a stated mass at a
disk loading within 20% of √(W/(2ρA)). A stage with no exit is a wish.

### R9 — Cross-cutting: performance, determinism, saves, and the walking CoM

Things that ride every stage rather than following one:

- **Performance, with numbers instead of a promise.** The probe at 51 parts showed turning
  `body_lift` on everywhere was inside run-to-run noise (400 steps: 2.21 s baseline vs 1.95 s /
  2.01 s with coverage), so R1's marginal cost is **not** the force multiply — it is
  `bodyLiftSlopePerQ`, finite-differenced, i.e. two extra kernel evaluations per opted-in part
  per substep plus the `angleAxis` rotations. Meanwhile #1110 says hulls that do *not* opt in
  already pay 3 of 6 per-part silhouette columns (~4.6 MB, ~2.9k allocations at 200 parts), and
  #958's worst case — a tumbling ship paying an exact pass every substep, 17.1 ms at 400 parts —
  becomes the *normal* case for the diverging high-α stacks coverage can create. #1139 and
  #1110 land before the tank family. The roadmap already says pull performance forward
  (`:867-869`).
- **A determinism and sampling protocol for re-deriving ~27 pinned rows.** Our own determinism
  control `flight/1262-a` is knowingly `KNOWN-RED`; #1117 shows wall-clock-coupled flake; #1142
  shows print-quantum floors forcing 0.5 → 0.05 relaxations; #672 says nothing can replay a
  trace or A-B two builds. A plan whose central act is re-deriving numeric bands must state how
  many runs, what spread is acceptable, which cases run `RUNS 2`, and how a band *re-derivation*
  is told apart from a band *widening* in review.
- **Saves and existing player ships.** Aero anchors are not embedded in a save, so a coverage
  change silently re-flies every saved hull. The mechanism for a hard line exists — a format
  version (`save.h:288 kSaveFormat = 4`) and refusals on geometry fingerprint changes (#1182).
  "No backward compatibility" is a legitimate answer; it is also a player-facing consequence of
  this programme's first-class stage, and it belongs in one sentence rather than silence.
- **Mass, fuel and the walking CoM.** Coverage moves the *lift* centre; burn and staging move
  the *mass* centre. #1203 is a live example of a mass re-weigh moving SM +0.55 → +0.31, and
  #500 says the SM number is not comparable between airframes. Nothing anywhere quotes CoM
  travel through a flight, so "how does my margin change as the tanks drain" is a design skill
  the game cannot show — and the tanks are the heaviest things players stack
  (`battery_r2.25h0.5625` is 9.8 t; `tank_r2.25h5` is 1.05 t).
- **#1353's coherence question:** see §7.

### 5.10 What this replaces

| here | on-file equivalents |
|---|---|
| R0 | roadmap 0.1 + 0.2 — the pair the closing note calls highest-leverage; #1231; #1214 and #1354 (both: work that lives in gitignored `tmp/`) |
| R1 | roadmap **2.9** (the one Stage-2 item that shipped outright; 2.4 landed but is contested) + its unpaid tuning debt, #1107's authoring half, #1141, #1140, #1108/#1109, and the review's body-lift line (§3, `:210`, `:267-272`); roadmap **2.6**'s damping-owner half (the law) |
| R2 | #487's controllability consequence, roadmap 2.7 (`#482 #501`), review P1, #500, #588/#566/#509/#603/#658/#1136 |
| R3 | roadmap 2.11 (flaps/slats/spoilers, never filed), roadmap **2.6**'s monotone-post-stall half, roadmap 2.2 (sweep/taper, never filed) |
| R4 | roadmap **2.3** (`#633`), roadmap 2.4 (largely landed) + #1210 |
| R5 | roadmap 3.6, #1206/#1207/#1234/#1236/#1332/#1237, review P1.4 |
| R6 | roadmap **2.10** (ground effect, [M], never filed); `findings/02` §3 gaps 3 and 14 |
| R7 | roadmap 4.1/4.2, #1099, #553, #554, #728, #340, parachutes-plan style staging |
| R8 | DESIGN.md `:33` future work + review P3.11 (props/balloons as their own design passes); `findings/02` §3.4/§3.5 (zero tickets). The roadmap's deferred list mentions no rotor or prop — it is not the precedent here |
| R9 | roadmap Stage 7 (`:867-869`, pull-forward), #1139/#1110/#958, #672, #1203/#500 |
| — | **unclaimed by any R stage**, deliberately: roadmap 2.1 (`#551`, one surface one law — a data pass open since 2026-11-01), and roadmap 1.5 / 2.12 / 3.8 / 4.5, which the on-file plans already refuse |

---

## 6. What each stage does to the airframes — and to the player

Seeded with measured baselines and with the coverage probe (§3.2). Blank means "not measured
yet, and R0 is what makes it measurable". The point of this table is that the **design point**
has to be re-authored in the same change as the physics — that is the whole reason
`res/ships/README.md` exists, and the first draft of this plan never cited it. Its L/D row is
**"8.1, measured off the log"** with "Target >= 10 either way; the lever left is the hull bill —
#558, and #1237 for the part that grows with angle" (`:24`, after #694 asked for a log number
instead of the analysis number), while the comparison table a few lines down still carries 8.64
and says so out loud (`:37`, "The row that did NOT move is L/D"). My own probe puts this
airframe's Ld median at 8.15 today — the ledger is honest, and it is the thing R1 has to rewrite
in the same commit as the physics.

| airframe | today (measured) | naive all-hull coverage (§3.2) | what the stages owe it |
|---|---|---|---|
| `skiff_trim` | SM +0.55, Ld med 8.15, hull bill 0.00 | SM unchanged, Ld med 8.22 | design row re-authored in the same change; per-family SM delta < 0.05 |
| `xr2` | SM +0.68, Ld med 2.03, `CpL +3.2..+4.6 m` | SM −18%, Ld med +11% | SM must not fall more than a stated amount; the hold-altitude fix (R5) |
| `spaceplane` | SM +0.67, Ld med 1.95, hull bill 0.00 | SM −20%, Ld med +10% | same as xr2 — it is the other shipped hull-borne airframe, and the ticket that measures the yo-yo quotes it too |
| `heavy_asp` (unwinged, 51 parts) | `CLa 0.00`, `SM -` dashed, AoA walks to 29.5° | **SM −10.9..−0.3**, AoA→45.5° | R1's stability gate: `SM ≥ 0` on every row, AoA < 15°. Today nobody flies this deliberately; the game does, every time a player stacks tanks |
| chined lifting hull (proposed) | does not exist as a buyable part | — | R0: a real palette part with a pinned polar; R4 gives it a Mach band |
| `racer`, `endurance_racer` | rows not extracted | — | R0 pins them. Note that the design ledger already has rows for the skiff lineage (L/D 7.91 → 8.64, SM +0.73 → +0.55 across three hull variants, `res/ships/README.md:87-91`) and none at all for these two |

Per stage, the player-visible line:

- **R0** — nothing feels different; everything is measurable, and there is a new hull to fly.
- **R1** — unwinged stacks become statically meaningful (that is the risk *and* the point);
  winged planes get a cheaper hull bill from the drag re-fit; `hull_lift_scale` turns it off.
- **R2** — the VAB tells you whether a build can hold its trim before you fly it.
- **R3** — flaps, real take-off and landing speeds, swept wings.
- **R4** — Mach 1 stops being a smooth cheat; a lifting hull loses its lift at speed.
- **R5** — jets hold altitude and climb; inlets work.
- **R6** — the deck behaves differently a metre above the runway.
- **R7** — reentry has limits you can see coming.
- **R8** — helicopters.

---

## 7. #1353 — where this plan answers it and where it does not

#1353 (open, High, L) asks whether an aero system built around part kinds is fitted to a game
where players place parts arbitrarily. It is a different question from realism, so it is a
cross-reference here, not the spine.

- **Answered by R1**: if lift comes from the *union silhouette* and every family either opts in
  or says why not, arbitrary placement stops producing "a hull with no air behaviour at all".
  The per-part credit machinery (#945) already handles occlusion and partial overlap correctly;
  that is the strongest evidence that arbitrary stacking is modellable.
- **Answered by R0's readout**: most of #1353's bite is the twelve silent exclusion routes. A
  part absent from the aero pass is not an approximation, it is a hole, and a readout naming the
  reason converts a mystery into a documented rule.
- **Not answered here**: the deeper coherence question — a player can author a shape no
  part-kind vocabulary anticipated, while our anchors are per-*def*. That is a design question
  (what *is* a part?), and #1353's remaining half is an audit of which laws are def-shaped and
  which are geometry-derived. It stays in #1353 rather than getting a fifth number; if nobody
  takes it, it will sit open exactly the way #551 has since 2026-11-01.

---

## 8. Programme risks worth naming out loud

1. **The cliff is stability on unwinged stacks, not lift on planes** — measured — and every
   guard rail this project currently carries is an L/D guard rail. Put the words "static margin
   goes negative on a naive coverage rollout: −10.9 m" in the plan, or the next reviewer will
   conclude we never looked.
2. **The pinned bands are tighter than the physics.** `flight/1211` pins `sm 0.66..0.71`
   (±0.025); a 10% stability shift reddens it. So the review burden arrives from changes that
   look small, and the pressure to widen a band will feel reasonable exactly when it is applied.
   Apply #1269's shape (sign + count + floor, reason in the file) to as many aero bands as
   possible **before** R1, not after.
3. **R0's new polar pins become the next two years' hostages.** One number per airframe at its
   design point, plus monotonicity and ceiling invariants across the grid — not 70 ranged rows.
4. **Two named places where a stage quietly turns into fudgery:** R1's band clause for round
   sections (the honest version is a fineness-ratio law) and R4's step-vs-ramp (a transonic hump
   coefficient is one tempting line). Both should be answered by the same Newtonian/slender
   blend that authored the 62 `drag_*_sup` sets. If either ends up with a magic number it must
   carry the authoring-licence sentence (`tmp/aero/work_order.txt:16`: invent it, write down the analogy
   and the consequence) — otherwise it is the #936 pattern with better manners.
5. **"Measure first" used as a way of postponing the fun.** Hence the three-commit cap and the
   flyable hull inside R0.
6. **A fifth numbering system becoming wallpaper.** §5.10 is honest that it is a proposal. The
   surgery — which of #1336, #1231, #1107, #1108, #1109, #1140, #1141, #1210, #551, #558, #936,
   #1214 gets which R-number, and what closes as superseded — has to happen in the same sitting
   as accepting this plan, or this report's value decays within a week.
7. **No revert policy without the knob** (§3.5).
8. **R1 as one unreviewable wall.** Bounded at 6–8 family commits, each self-describing.
9. **Realism items the findings name that this plan still defers — each with its reason**, so
   the deferral is visible rather than accidental. Cited by item number in `findings/02` §3,
   the list of gaps the tracker has no issue for: **gap 16, skin friction on a wetted area**
   (the missing half of #558, and the honest reason a plate band is the wrong ruler; lands
   inside R1 step 5's design), **gap 9, gusts and unsteady air** (#1242's limit cycle is being
   chased in a world with no unsteadiness; the damping this plan blamed for it is emergent and
   now measurable — `--sweep-rate`, #1377 — so what stays deferred is the unsteadiness itself,
   and R8 needs
   it), **gap 14, the vertical aero centre** (`CpL`/`SideCp` give fore-aft only, and the
   deck/gear-load cluster needs up-down; lands with R6), **gap 12, thrust-line pitch moment**
   (cheap, already in hand, plausibly bigger than several open trim tickets; lands with R5).
   **Aeroservice/repair/inspection** is out of scope for aero realism and is named here because
   R7 introduces the game's first way to lose something while there is no way to fix anything.

---

## 9. The next commits I would make

Amended 2026-12-03. Most of what this section listed a day ago is already on master:
`test_drag.cpp`'s stale claim is gone, the face-integral probe is
`utils/aero_faceprobe.cpp` / `make aero-faceprobe`, `--aero-sweep` is the wind-tunnel CLI,
`liftbody_4m` and `liftbody_2m` are palette parts (#1231), the shipped polars are pinned
(#1375), `hull_lift_scale` shipped (#1378) and #1141's α-shape is decided. The one item that
did not land is the gate. What is left, in order:

1. **#1380 — the third gate: half landed, and the other half is #1369.** The airframe
   witness is on master (`flight/1380-a`, `KNOWN-RED`): `SM ≥ 0` at level flight on the
   two-hull stack, reading −0.183333 m. The per-family generator bound is deleted (§3.6's
   second amendment — a lone hull is arithmetically neutral, so it could only ever assert
   nothing), and the VAB half belongs to #1108, not here. #1377's companion landed with it —
   `flight/1380-b`, green and mutation-checked, net damping on every attitude a lifting stack
   reaches. What is left of this ticket is therefore the geometry decision, which is the next
   item: the witness exists precisely so that decision has a number to move instead of a
   feeling.
2. **#1369 — the hull the palette sells turns itself over in ~50 s.** Decide it against
   #1380's pinned `SM`: incidence/trim, a smaller anchor, or a section change.
   `flight/1097-a` pins the runaway today and `flight/1380-a` pins the stack's margin, so a
   real fix greens one on purpose and reddens the other to be updated.
   *Amended 2026-12-03: the cause is measured, and it is none of the three options as framed.*
   `--hull-lift-scale` leaves the single hull's `tauP` **bit-identical** at 0x, 1x and 2x, so the
   couple is not hull lift and no anchor change touches it. The arm is the shipped section's own
   area centroid, `y = −0.003535 m`, and `tauP / (q·CdA)` at α 0 is the same 3.53 mm. That is
   **not an authoring slip** — `utils/art/gen_hull.py` puts the chines "just below the midplane"
   on purpose, and its docstring says the top-to-bottom asymmetry is what makes the part a
   lifting body rather than a plate. So every section change here is a design decision, and the
   four worth deciding between are measured (8500 m, M 0.3, posed):

   | section | `tauP` at 0 / +20 / +30 deg | shape in α | what it costs |
   |---|---|---|---|
   | shipped, chine at `y = −0.05` | +1.83 / +16.58 / +32.76 | **even** — a bias, not a spring | — |
   | chine on the mid-plane | 0 / 0 / 0 | none | nothing: `CdA`, `A`, `SideCdA` identical to shipped |
   | same shape, reference moved onto its section centroid | −0.0003 / +7.91 / +16.86 | still even, half size | nothing (shape untouched) |
   | boat tail, half-thickness 0.45 m fore → 0.15 aft | 0 / −318 / −576 | **odd** — a real spring | frontal area 1.98 → 2.97 m² |

   The spring is the interesting one and it does not fly. `dtauP/drate` for a lone hull is −0.0
   to −1.9 N·m per rad/s at any attitude, so against that stiffness (~−911 N·m/rad) the damping
   ratio is ~0.001: flown, the boat-tailed hull swings −131°, +36°, −100°, +91° with no decay in
   52 s. Damping is the distribution's **second** moment and one part has no lever to buy it
   with — the two-hull stack of #1380 reads −134 N·m per rad/s, ~70x the lone hull's. So the
   section decides only whether the hull diverges, sits neutral, or rings; hands-off stability
   needs a second part, SAS, or the honesty that `res/ships/liftbody.json` is a law bed rather
   than an airframe.
3. **R1's first family opt-in — attempted 2026-12-03, and it refused.** Boxy/probe parts were
   the family; the values were to be derived (§5 R1 step 4). They cannot be, with what the repo
   owns, and the attempt left the instrument and the refusal behind instead: findings/06.
   The face probe now prints a **signed** low-alpha lift slope in the kernel's own units
   (`ahat`, over `visible`), and across the 75 hull defs **64 measure a negative slope**
   (median −1.525) — a blunt front cap's tilt, which the union already bills as
   `drag_forward`. Only 9 pointed defs are positive (+0.68 … +1.71: the noses, capsules, gear
   legs), which inverts the family order: boxes are not the lifting sections, noses are.
   Meanwhile the pair ceiling is loosest where lift is least credible — 2.310 for `rcs_box`,
   which would happily carry `body_lift` 2.2 because the gate only asks whether a part glides
   better than a plate — and tightest where it is most credible (0.772 for `nose_cone_r1h3`,
   under its own measured +1.576). Swept, not argued: 11 boxy defs at 0.83 on `xr2` buys
   `CLa` **+0.23%**, SM 0.6784 → 0.6717, L/D +0.2%, `dtauP/drate` −10718 → −10774 (still
   damping). Nothing in that is worth a balance change with no derivation behind it.
   **What R1 needs before any opt-in is one instrument, not two:** a subsonic fineness-ratio
   law — `cl_alpha` for the lift half (§5 step 4) and the same function for the drag pair
   (step 5, the 50–500% product). The probe's integral is supersonic-only; the subsonic
   anchors beside it are hand-authored.
4. **R0's one remaining straggler — landed 2026-12-03 (4871fdd4):** the per-part force dump
   naming the law or one of the exclusion reasons (the actionable half of #1353). `--force-log`
   rows now carry `part=<def>`, and under them the pass prints a row per part that got no bill
   of its own — mount arm, `cdA=`, `refused=`, and which route left it out — gated on
   `recordForceVecs` so the hot path pays nothing. Two things it said before any test was
   written: on both `xr2` and the spaceplane the part with no row is `nose_cone_r1h3`, and it is
   not free — **0.5 m²** and **2.45 m²** of CdA respectively, all of it inside the union's single
   axial force at the cp, which is one row and wears no name; and stowing the gear turns three
   force rows into three rows naming #1305, so the ledger stays closed across a latch that
   changes which parts are projected. Gated by `flight/1353-a` (nine claims; naming one
   crossflow site `nullptr` reddens the three naming claims, dropping the stowed-gear route
   reddens the sentence claim alone). Three of the twelve routes stay unspellable on a part row —
   the ship-wide `rho < kRhoFloor` / `v² ≤ 0` return, lateral occlusion (unmodeled), and fuel
   links/contents not being `Part`s — and the row's wording does not claim otherwise.
   The other straggler
   is gone — `coverage_math.py` was retired rather than promoted (its math lives in
   `test_aerosweep`), and #1354 and #1214 both closed on 2026-12-03, #1214's tool half landing
   as `utils/aero_faceprobe.cpp` / `make aero-faceprobe`.

That ordering is this report's own doctrine — bounded and measurable before fidelity — applied
to a stage that turned out to have a wrong prerequisite in it.

---

## 10. Open questions for you

Three of the questions this report first drafted are settled by measurement, so they are
answered here rather than asked:

- **How much should a stack of cylinders lift?** Near zero, and the plan should say so plainly:
  naive coverage on an unwinged stack gives `CLa −42 m²/rad` and `SM −10.9 m` and walks AoA to
  45°. Real lifting bodies are chined; our tanks are round. So: real values on chined/boxy
  parts, near-zero on bare cylinders, and let the stacked hull's own silhouette do the rest. If
  you would rather a rocket-shaped stack fly like a lifting body, that is a *design* choice
  about what cylinders are — it changes R1's authoring, not its order.
- **Damping before or after coverage?** Neither, and the question was malformed. There is no
  damping law to schedule: the unwinged stack already pulls **−3.7e5 N·m per rad/s** out of its
  own rotation (#1377, `--sweep-rate`), and coverage makes that *better* (−4.6e5) while making
  SM worse, because damping is the distribution's second moment (`Σ cdA·x²`) and SM its first
  (`Σ clA·x`). What goes before coverage is the **bound** — #1380.
- **Is a chined lifting-body part something players should have now?** Moot: it shipped (#1231,
  two sizes). The answer arrived as #1369 — it tumbles itself over in ~50 s — which is why
  item 2 of §9 is a bug fix rather than a launch decision.

Still genuinely open:

1. **How much of the supersonic step (#1210) do we want before reentry?** A step is more correct
   and much less forgiving to author. It is also the thing that makes flying through Mach 1
   *feel* like something.
2. **Where does the balance live once hull lift and the drag re-fit land?** `hull_lift_scale`
   makes it switchable per save; the harder question is whether the shipped airframes' design
   rows in `res/ships/README.md` move toward the L/D ≥ 10 target in the same change or hold and
   move later.
3. **Should the hull-lift kernel be pump-free by construction (#1377)?** Its own damping share
   turns positive past ~60° alpha — `sinα·cosα` inverts beyond its 45° peak and the law has no
   stall shape — and shipped form-drag damping currently outweighs it there. Do we bound the
   kernel, accept the pump and name its band, or wait for R3's camber/stall work to remove the
   cause?
   *Measured 2026-12-03, so the question has a place in it now:* the crossover sits **between
   60° and 80°** (hull share −2.3e3 at 60°, +1.14e4 at 80°, against a −2.61e5 net), on a
   scratch catalogue whose recipe is written into `flight/1380-b`. **No shipped content
   reaches it** — a lone hull books −0.0 at every attitude, and the two-hull stack is damping
   from 0° to 80° — so the decision is owed before the coverage opt-ins, not now, and
   `flight/1380-b` reddens if anyone takes it by accident instead of on purpose.

---

## 11. What I would not do

- Do not widen a pinned band to make a lift change pass. Re-derive it from R0's instrument and
  write the reason in the case file. `flight/947-a` is the model: it dropped its band and
  replaced it with a sign, a depth count and a floor, with the reason in the file.
- Do not unify lift onto the silhouette (#1097). Two laws stay.
- Do not retune coefficients to fix a mass or geometry error (#936 / hull-drag §5), and do not
  let the drag re-fit and the pair band be merged pointing opposite ways (§5 R1 step 5).
- Do not build the hypersonic regime before R4's measurement (#1099); do not ship the scramjet
  without the thermal-choke ceiling the review insists on (P1.4's caveat — gating it on #1210 is
  my addition, not the review's); and do not trust any reentry test before #340 is fixed
  (`tmp/aero/work_order.txt:99`: "#340 goes before ANY reentry test").
- Do not author an `H` (scale-height) or any per-part guess in a drive-by — #625's warning still
  holds: it moves drag, q, the jet gate, `top()` and every band.
- Do not gate parts in the VAB (`tmp/aero/work_order.txt:14`). Tell the player, do not refuse them.

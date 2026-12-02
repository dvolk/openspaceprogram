# Conceptual review: what this plan gets right and what it misses

Verdict up front: the **investigation** answers the ask and should be treated as settled
reference. The **plan** does not yet — it has exit criteria for 3 of 8 stages, it sequences
the damping work against its own stated physics, it puts the regime it calls "the least
believable" (big jets) behind a regime whose failure mechanic does not exist, and it never
asks whether a plane with 74 lifting hull parts is *controllable* or what the player is told
about it. I ran measurements that change two of its central assumptions (§"the cliff is not
where the plan thinks it is"). Everything below is a position, not an option list.

---

## What is right and should not be changed

1. **R0 first, and specifically the three R0 items that make a law change visible**: the
   shipped-airframe polar pin, the per-part force + arm + law-name dump, and naming the
   twelve silent exclusion routes in a readout. The measurement-before-fidelity rule is the
   only thing all four on-file plans agree on, and the record shows it getting under-delivered
   (roadmap 0.1 still unfinished; #655 closed "shallow"; #1205 five days late). Starting there
   is not timidity, it is the one documented debt.
2. **Coverage framed as a price rule, not a switch.** Pulling the pairing discipline out of
   `shipdef.h:558-577` and running it over all 74 hulls is the strongest move in the report.
   It proves the rollout is blocked by two named arithmetic gates plus one physics bug
   (#1141), and it proves the *ceiling* gate is not binding for blunt hulls (2.20 vs 0.65).
   That converts an aesthetic argument into numbers, which is what a plan of this size needs.
3. **#1141 first inside R1, and #1108/#1109 *with* the coverage, not after.** Both are the
   right call for the right reason: shipping lift the pad still reports as `CLa 0.0 SM -` is
   precisely the "invisible simplification" the project's own acceptance test forbids.
4. **#1353 as cross-reference, not spine** — and the honest split (R0.5 answers half of it;
   "what is a part?" is a design question that deserves its own answer). Correct, and the
   report resists the temptation to make a tracking thread the programme.
5. **The bound prior decisions, quoted, with reversal history.** #1097's *Do NOT unify all
   lift onto the silhouette*, #1099's *Do NOT build yet*, #929, #473, the #936 retune that
   never got a commit, `work_order:42` DEFLECTION ONLY — plus the uncomfortable fact that
   roadmap 2.4 was *decided against* on 2026-11-09 and shipped on 2026-11-26. A fifth parallel
   plan that did not do this would be worthless.
6. **Rotorcraft last, stated plainly**, with the reason ("so nobody builds a helicopter out of
   the current laws and calls it a bug"). Also right: it is flagged as its own programme, not
   a ticket.
7. **Performance as cross-cutting rather than a stage**, citing the roadmap's own
   `:867-869` pull-forward instruction. The shape is right even though the content is thin
   (see below).

---

## Where I disagree, with the argument

### D1. R2 (rate damping) must not come after R1. Split it: the damping law goes inside R1, before the tank family.

The report states the physics correctly — *"Adding hull lift without damping makes the game
less controllable, not more realistic"* — and then puts damping in the next stage. That is
sequenced against its own argument, and the numbers are worse than the rhetoric suggests.

There is **no `−k·ω` law in the game**; every ounce of damping comes from `localFlow`'s
`v_rel + ω×r`. So damping scales with **lever**. Hull lift is, by construction, applied at
the part's projected silhouette centroid near the middle of a stack — i.e. exactly where
`ω×r ≈ 0`. Coverage therefore adds lift and moment with **no** compensating rate coupling at
all. This is not a feeling, it is a structural property of the codebase.

Measured (scratch catalogues in `tmp/aero_review/`, all hull defs given `body_lift` with **no**
drag re-fit — an upper bound and pair-illegal, deliberately, to bound the cliff):

| run | baseline | every hull `body_lift 0.40` | every hull `body_lift 0.65` |
|---|---|---|---|
| `xr2` `flying-cruise`, 1500 steps | `BodyCdA 0.00`, `SM +0.68`, `Ld 2.00..2.08`, `AoA 2.9..3.0` | `BodyCdA +0.10`, **`SM +0.61`**, `Ld 2.14..2.21`, `AoA 3.2` | `BodyCdA +0.17`, **`SM +0.56..0.57`**, `Ld 2.22..2.29`, `AoA 3.4` |
| `skiff_trim` same bed | `BodyCdA 0.00`, `SM +0.55`, `Ld 8.10..8.14` | `+0.03`, `SM +0.55`, `Ld 8.15..8.19` | `+0.05`, `SM +0.55`, `Ld 8.17..8.21` |
| `heavy_asp` (51-part unwinged stack) `flying-cruise`, 400 steps | `BodyCdA 0.00`, `CLa 0.00`, **`SM -` (dashed)**, AoA walks 9.9°→**29.5°** | `BodyCdA 6.7→32.3`, `CLa −8.9..+35.4`, `SM −6.4..+15.6`, AoA→**38.6°** | `BodyCdA 10.9→57.9`, `CLa −42.4..+57.6`, **`SM −10.9..−0.3` on every row**, AoA→**45.5°** |

Read that table, because it is the whole argument:

- On an **unwinged stack** coverage is not a tweak. The ship-level lift slope goes from
  *literally no answer* (`CLa 0.00`, `SM -`) to **negative static margin, −10.9 m**, with the
  AoA excursion growing from 29° to 45°. The hull's body-lift centre of pressure sits well
  forward of the airframe's neutral point (`CpL +4.1 m`, `FormCp +3.4..3.7 m` on `xr2`), so
  hull lift **eats** margin: −10% at 0.40 and −18% at 0.65 on `xr2` alone.
- On a **winged plane at cruise** the lift itself is a 1–3% effect. The cliff the report
  fears is not where the report is looking.
- The game has no rate law, so nothing settles any of that.

What breaks if the order stays as written: (a) every R1 family commit lands a stability
regression with no compensating law in the same stage, and the owner flies a worse game for
weeks; (b) the pinned bands get re-derived **twice** — once for lift, once for damping —
which doubles the exact cost the report identifies as R1's main expense. The tracker already
votes the same way: the 12 open High `Topic/Aero` issues are handling and stability (#487,
#482, #507, #561, #562, #658, #551, #716, #399, #403), while the coverage ticket #1336 is
Medium/M.

**Position:** split R2. The geometry-derived rate-damping law lands as **R1 step 1b**, after
#1141 and the chined section and **before** the tank family, with the R2 label kept for its
readout tail (#501's yaw margin, the still-open deadbeat half of #1219). If the owner refuses
a new law before coverage, then coverage must be capped by the stability gate in the exit
criteria below — not only by the L/D pair gate, which does not see it.

### D2. The pair test is the right discipline and the wrong gate: it prices efficiency, not stability.

`body_lift ≤ 1.05·2√(drag_side·drag_forward)` and broadside ∈ 1.17–1.28 are both statements
about force **magnitude**. Nothing in the catalogue, the tests, or the plan constrains **where**
the lift acts — and #1109 says the shipped hull slope's lever term `d(cp)/dα × F` is *exactly
zero* for mount-centred parts, i.e. the model is blind to the one number that decides whether
coverage is flyable. A rollout can pass every gate the plan states and produce the `SM −10.9 m`
stack above. Add a third gate, computed by the generator from the def's own mesh and mount: a
per-family **moment** ceiling (this def's `body_lift × lever` contribution to the neutral point
≤ a stated fraction), and a per-airframe SM-delta assertion in `test_stability`. That is a
derived quantity the generator already has, not a fudge.

### D3. R6 (air-breathing) is in the wrong place, and it should be cut in half.

The report grades big jets **C**, calls them "the one where our model is currently the least
believable", and then schedules them **after reentry**. Reentry has three blockers the report
itself lists: `work_order.txt:99` ("#340 goes before ANY reentry test"), #554 at XL with the
load path unowned, and heat parked at #728 with the harder fact that **the game has no failure
mechanic at all** (`work_order:57`). The jet family has five open tickets with measured numbers
and no blockers (#1207 inlet billed as solid wall, #1236 yo-yo, #1332 cannot hold altitude,
#1234 exhaust-scale leak) plus #1237, which #1236's own comment says is "a quarter of the bill
this ticket's engine is fighting".

**Position:** move the *make big jets fly* half (#1207, #1236, #1332, #1237) to immediately
after the merged R1+damping stage. Keep the scramjet/high-Mach half where R6 is, still gated on
#1210 and a thermal-choke ceiling. What breaks otherwise: the programme spends weeks on a
regime whose consequences are unbuilt, while the regime the owner named ("big jets") stays
unflyable — and the report's own doctrine says do the cheap measurable thing first.

### D4. R3 and R4 both edit the same band; merge them, and separate camber out.

`regimeMix` is written **once** so `liftSlopeMach`, `waveCd` and the #635 cd anchors cannot
unshare the 0.75–1.25 band (`drag.h:475-479`). Splitting Mach-dependent `CL_max` (#633, R3)
from the join's shape and `body_lift`'s missing band (#1210, R4) means changing one blend in
two stages and pinning it twice, with a real chance the first stage pins a shape the second has
to undo. Merge #633 into R4. Keep camber/flaps as its own **authoring/part-feature** stage — it
is not a regime, and it has to answer `work_order:42`'s "ALPHA = 0 is the ONLY pitch
equilibrium" sentence, which is a different conversation.

### D5. Ground effect must not live inside R7.

The plan mentions ground effect once, as a rotorcraft prerequisite. But the report's own §2
says four of the five newest open High flight bugs are about the **deck** (#1290, #1262,
#1261, #1258), and findings/02 §3.3 names ground effect as "the missing explanation candidate
for *the plane rolls on the take-off roll* that #1290 had to attribute to crosswind alone".
Roadmap 2.10 sized it [M]. A height-in-chords lift multiplier plus the matching induced term is
cheap off geometry the code already has. **Position:** make it its own small stage after the
deck work, or disclaim it out loud in §9 with a reason. Burying it behind a rotorcraft
programme is how a plan says it cares about the deck and then leaves the air above the deck
unmodelled — which is the invisible-simplification failure the project has already named.

### D6. The plan understates the drag half of R1, and the two directions of travel conflict.

R1 mandates re-fitting the drag pair in the same commit as the lift, and reads the plate band as
"a few percent" (tank broadside 1.32 → 1.28). Meanwhile #558 says a long thin tank's honest drag
is **5–10× smaller** than a flat plate, and #936 says the tank family authors `drag_forward` 1.0
where the geometrically identical fuselage authored 0.1. Those are not the same edit. Applying
#558 honestly pushes `drag_side` far *below* the plate band — which then makes the pair test
refuse lift for exactly the families R1 wants to opt in. The report's own table shows the
symptom: slender `nose_*` get legal ceilings of 0.77–1.18 while fat cylinders get 2.0–2.3.
The plate band systematically forbids slender hulls from lifting and permits blunt ones to,
which is a statement about L/D bookkeeping, not about who makes lift.

**Position:** the band has to become a function of fineness ratio, derived from the same
Newtonian/slender blend R1 step 1 installs — not "a second clause for round sections". Land
#558 and #936 inside R1 step 4 or explicitly after it. Otherwise step 4 and #558/#936 will be
merged pointing in opposite directions and one will be reverted: that is literally the
"two corrections for one error" failure the report quotes from hull-drag §5.

Also say plainly which product R1 is selling: at aircraft cruise my probe puts hull *lift* at
`BodyCdA ≈ 0.10..0.17 m²` against a body bill near 2.5 m² — 1–3%. The drag re-fit is the 50–500%
one. If R1's "biggest realism win per unit of work" is really the drag fix, say so; the lift is
the part that matters where there are no wings (ascent at max-Q, reentry, the lifting body).

### D7. R0 is too big, and nothing in it is flyable.

~4 tickets of tooling before anything the owner can feel, in a repo whose record shows
measurement stages getting abandoned (#655 closed shallow, 0.1 unfinished, #1205 still open).
§7's "next three commits" are: an anchor fix, a polar pin, a kernel decision — none flyable.
**Position:** cap R0 at three commits and land **#1231 inside R0** — the chined hull
`tmp/night14/gen_hull.py` already emits becomes a real palette part — so the first shipped
thing is a hull the owner can fly, and it moves the bands once instead of twice. Related and
missed: **#1214** ("the cd numbers we pin are measured by a tool that lives in gitignored
`tmp/`") means R0's instrument must promote `coverage_math.py` / the Newtonian face-integral
probe into `utils/`, or the new polar pin inherits the same unstamped provenance it is meant
to fix.

### D8. "Does the report answer the ask?" — yes on investigation, not yet on plan.

Lift coverage is first-class (§3 + R1) and #1353 is a cross-reference: both as ordered. But the
plan justifies per-stage entry/exit criteria ("without those, aero work here gets declared
finished when the law lands") and then supplies exits for **only R0, R1 and R2**. R4 and R5 have
entries and no exits; R3, R6, R7 and R8 have neither. And it never states what the stages do to
the shipped airframes or to a player's existing ships. That is the gap the last section fixes.

---

## What the plan does not mention at all

Ranked by how much it would change the plan.

1. **Control authority and flyability of the new airframe — and what the player is told.**
   The plan changes lift and stability and never asks whether the surfaces can hold the result.
   The whole backlog of that theme is already open and untouched by any R stage: #588 (longer
   wings halved roll response, *nothing quotes roll authority*), #566 (ailerons at the root,
   worth ~7%), #509 (a mis-oriented mount delivers a sixth of its apparent authority, silently),
   #603 (command and trim spend the same travel), #658 (a switched-off surface still flies the
   hull through its trim), #1136 (a winged hull turns itself upside down at 40 m/s with only a
   capsule's 100 N·m), #1240/#1242/#1325 (the air holds dive a plane and do nothing), #501 (no
   yaw margin), #500 (SM in metres is not comparable between airframes). Note the recorded user
   decision **"no VAB gating for new airplane parts"** (`work_order.txt:14`) — so the answer is a
   *readout*, not a refusal: an available-authority-vs-required-authority row at the design q.
   This is the biggest hole: it adds a sibling deliverable to R1 and gives R1 a real exit.
2. **A playable default / difficulty switch for the coverage change itself.** The plan quotes
   "Every realism feature needs a playable default or a difficulty switch" and proposes no knob
   for the most balance-changing item in the game. The mechanism already exists and is one
   scalar: `--exhaust-scale` (`cli.h:91`) is save-scoped (`save.h:354`), synced onto every ship
   each tick (`tick.cpp:179`), and exposed on the New Game sheet (`gameui.cpp:8445` "Exhaust
   velocity scale (difficulty)"). A `hull_lift_scale` (0 = wings-only, 1 = derived) is nearly
   free, makes the rollout reversible per save, and turns the balance cliff into a testable A/B.
   It would change R1 from a bet into an experiment.
3. **The design point — what the airframes are *for* after coverage.** `res/ships/README.md` is
   the project's own answer to "a law change is judged against these numbers, not last week's",
   and the plan never cites it, never quotes a target, and never says its rows get re-authored
   in the same change. Without a target, "re-derive the bands from the R0 polar" is circular:
   the polar describes whatever the sim does. The design file and the log already disagree
   (#694: README's 8.6/8.64 vs the log's 8.07..8.13), and the README's own L/D target is
   "≥ 10", which the hull bill is what blocks (#558, #1237).
4. **A determinism and sampling protocol for re-deriving ~27 pinned rows.** The repo's own
   determinism control `flight/1262-a` is `KNOWN-RED`; #1117 shows wall-clock-coupled flake;
   #1142 shows print-quantum floors forcing 0.5→0.05 relaxations; #672 says nothing can replay a
   trace and nothing can diff two builds. A plan whose central act is re-deriving numeric bands
   must state: how many runs, what spread is acceptable, which cases run `RUNS 2`, and how a
   band re-derivation is distinguished from a band widening in review.
5. **A `--aero-sweep` CLI — a wind tunnel over the shipped catalogue.** It is the one prior
   recommendation findings/04 records as *never contradicted* (the 11-27 review's own reflection,
   `:612-614`), and R0 does not claim it. It is simultaneously the cheap re-derivation tool for
   the 27 bands and the only aero instrument a player or modder could ever use ("how does this
   ship fly at M 1.5" without a harness). It is cheaper than the unit pins for the developer and
   priceless for everyone else. It belongs in R0.
6. **Performance with numbers, and the two tickets coverage *activates*.** My probe: at 51 parts,
   turning `body_lift` on everywhere was inside run-to-run noise (400 steps: 2.21 s baseline vs
   1.95/2.01 s wall including startup), so R1's marginal cost is **not** the force multiply —
   it is `bodyLiftSlopePerQ`, finite-differenced, i.e. **two extra kernel evaluations per
   opted-in part per substep** (plus the `angleAxis` rotations). Meanwhile #1110 says hulls that
   do *not* opt in already pay 3 of 6 per-part silhouette columns (~4.6 MB, ~2.9k allocs at 200
   parts), and #958's worst case — a tumbling ship paying an exact pass every substep, 17.1 ms at
   400 parts — becomes the *normal* case for the diverging high-α stacks coverage creates. R8
   should name #1139 and #1110 as must-land-with-R1 and give a pass cost number, not a promise.
7. **Mass, fuel and the walking CoM.** Coverage moves the *lift* centre; burn and staging move
   the *mass* centre. #1203 is a live example of a mass re-weigh moving SM +0.55→+0.31; #500
   says the SM number is not even comparable between airframes; nothing anywhere quotes CoM
   travel through a flight. If hulls lift, "how does my margin change as the tanks drain" becomes
   a design skill the game cannot show — and the tanks are the heaviest things players stack
   (a `battery_r2.25h0.5625` is 9.8 t; `tank_r2.25h5` is 1.05 t).
8. **Realism items the findings name and the README drops without a "not now, because":**
   sweep and taper (02 §3.7 — swept wings are *the* geometry of the big-jet regime the quest
   names, and the mount system cannot even author it: `drag.h:746` "rolls a chord but cannot
   sweep it in plan view"); **thrust-line pitch moment** (02 §3.12 — cheap, already in hand, and
   plausibly bigger than several open trim tickets); the **vertical** aero centre (02 §3.14 — the
   deck/gear-load cluster needs it and `CpL`/`SideCp` only give fore-aft); **skin friction on a
   wetted area** (02 §3.16 — the missing half of #558, and the reason a plate band is the wrong
   ruler); gusts/unsteady air (02 §3.9 — #1242's limit cycle is being chased in a world with no
   unsteadiness, and R7's drones care).
9. **What happens to a player's existing ships and saves.** Aero anchors are not embedded in a
   save, so a coverage change silently re-flies every saved hull. The project has a format
   version (`save.h:288 kSaveFormat = 4`) and does refuse saves on geometry fingerprint changes
   (#1182), so the mechanism for a hard line exists. "No backward compatibility" is a fine answer
   — but it is a player-facing consequence of the plan's first-class stage and belongs in one
   sentence, not in silence.
10. **Aeroservice / repair / inspection as mission consequences.** Out of scope for aero realism,
    but §9 is exactly where to say so, since heat-and-loads (R5) is otherwise the game's first
    way to lose anything and there is no way to fix anything.

---

## Exit criteria that need to become binary

| old text | proposed testable text |
|---|---|
| R0 *Exit*: "changing one coefficient in `gen_parts.py` reddens or visibly moves something that names the ship and the number" | `python3 utils/art/gen_parts.py` re-run with the `wing` def's `drag_forward` changed 0.010→0.012 makes **`make test` exit non-zero** (specifically `test_drag`/`test_aerosweep`/`test_stability`). And `grep -c "catalogue's numbers" tests/test_drag.cpp` returns **0**, with the 0.03-vs-0.010 disagreement gone from the tree. |
| R0.3 q / max-Q | `./osp … --drag-log \| grep '^\[drag\]'` yields **every** row carrying `q=` (ship-level, air-relative — the per-part `[surface] q=` already exists, so the gap is the ship number and the peak), plus one final row carrying `qpeak=`; a `[drag]`-row regex assertion for both. |
| R0.4 per-part force dump | One flag prints **one row per part per tick** with `F`, `arm`, and the law name; the `xr2` repro prints ≥27 such rows, and every hull row names either a force or one of the twelve exclusion reasons from findings/01 §4. |
| R0 *new* (missing) | `./osp --aero-sweep --ship res/ships/xr2.json --alpha -6,0,4,8,12 --mach 0.3,0.9,1.5` prints a tabulated polar to a file under `tmp/`, for a shipped hull, with no harness. (#1214's gitignored-tool problem fixed at the same time: probes live in `utils/`.) |
| R1 *Exit*: "every shipped hull family either carries a derived `body_lift` or carries an explicit comment saying why it does not" | A unit test asserts: for all **74** hull defs, either `body_lift > 0` **and** `make test-parts` (`gen_parts.py --check --strict`) reproduces it, or the generator carries a reason string naming the refusing ticket. Count must print `74/74`. |
| R1 *Exit*: "`xr2`'s `BodyCdA` is non-zero" | `SDL_VIDEODRIVER=offscreen ./osp --time-accel 1 --startship xr2,res/ships/xr2.json,Kerbin,flying-cruise --sim-steps 1500 --drag-log --no-paint` → `min\|BodyCdA\| ≥ 0.05 m²` and `max ≥ 0.15 m²` over all 25 rows, pinned in a named new `flight/` case. |
| R1 — **the missing stability exit** | Same command for `heavy_asp,res/ships/heavy_asp.json,Kerbin,flying-cruise --sim-steps 400`: **`SM` is non-dashed and ≥ 0 on every row** and AoA stays under 15° for the whole run. (Reference points from this review: baseline `SM -`, AoA→29.5°; naive all-hull 0.65 → `SM −10.9..−0.3`, AoA→45.5°.) Per-family commits must state the SM delta on `skiff_trim`, `xr2` and `heavy_asp`; any family moving SM by more than ±0.05 m carries the number in the commit body. |
| R2 *Exit*: "a stacked cylinder column with no fins oscillates and settles instead of ringing" | `flight/585`-style glide: **phugoid amplitude halves within 2 cycles**. `flight/1236`'s tail altitude band at lever 0.4 shrinks from 379 m to **≤ 150 m**. A new `[drag]` column `zetaP=` reads **≥ 0.05** for `skiff_trim` at cruise (today no such number exists anywhere). |
| R3 — **no exit at all** | #633: `CL_max` peaks between M0.75 and M0.9 and falls after it; `test_drag.cpp:1973`'s "one authored stall angle at every Mach" pin is **replaced**, not widened, and the replacement pins the peak's Mach as well as its value. |
| R4 — entry only, no exit | `--aero-sweep --mach 1.05` on `capsule_r0.5h1.5` gives cd within **15%** of Newtonian nose-on 0.234 and base-on 2.000; `body_lift` at Mach 4 equals the `liftSlopeMach`/Ackeret-consistent value within **20%** (today it is unchanged from subsonic); the step-vs-ramp decision is recorded in #1210 with the sweep table attached. |
| R5 — entry only, no exit | `flight/NNNN-hull-crosses-the-air-top-at-warp-N` agrees with the same pass at warp 1 to within 1% on summed aero force (**#340 fixed**), and the recorder reports `qpeak` per flight with a per-part `|F|`/rating refusal at load. Heat: a case proving **no part is lost** with the difficulty switch off (roadmap `:961` "destruction is a difficulty option"). |
| R6 — none | `flight/1332`'s XR-2 holds altitude at lever 0.4 with sink **within ±0.5 m/s of zero** (replacing the pinned "3.6 m/s glide and never stops" claim); after #1207, `flight/1206`'s `jetA == 0.0 on every row` becomes `jetA > 0` for an inlet-mounted engine. |
| R7 — none | Either a written design pass is the exit (a document answering disk loading, propwash, autorotation, hover stability, and its relationship to ground effect), or a rotor part holds a stated mass at a disk loading within 20% of √(W/(2ρA)). Do not leave it with no exit — a stage with no exit is a wish. |
| R8 — "measure the pass cost before and after R1" | A `[perf]` row prints the aero pass cost for a 400-part stack; R1's family commits move it by **< 20%**; #1139 and #1110 land before the tank family; #958's tumbling scenario has a printed chart-hit-rate number. |

---

## Programme risks to name in the report

1. **The cliff is stability on unwinged stacks, not lift on planes** — measured above — and every
   guard rail the plan carries is an L/D guard rail. The plan's risk section should say the words
   "static margin goes negative on a naive coverage rollout" and quote the `SM −10.9 m` case.
2. **The pinned bands are tighter than the physics.** `flight/1211` pins `sm 0.66..0.71` (±0.025);
   my 0.40-per-hull probe lands SM 0.61 and reddens it on a 10% stability shift. So the review
   burden will arrive from changes the report considers small, and the pressure to widen a band
   will feel reasonable at the moment it is applied. The fix the project already proved —
   #1269 replacing `flight/947-a`'s band with a sign + depth count + floor — should be applied to
   as many aero bands as possible **before** R1 starts, not cited as an exemplar afterwards.
   findings/04 already carries the line: *"Prefer invariants to goldens. A golden is a number
   with a hostage."*
3. **R0's new polar pins are the next two years' hostages.** Pin one number per airframe at its
   design point plus monotonicity/ceiling invariants across the grid; do not pin 70 ranged rows.
   R0's exit currently reads like the latter.
4. **Two specific places where a stage quietly becomes physics-fudgery:** R1's "second clause for
   round sections" (that is band design, and the honest version is a fineness-ratio law) and R4's
   step-vs-ramp (a transonic hump coefficient is one tempting line). Both should be answered by
   the same Newtonian/slender blend used to author the 62 `drag_*_sup` sets. If either ends up
   with a magic number, it must carry the authoring-licence sentence (`work_order:16`: invent it,
   write down the analogy and the consequence) — otherwise it is the #936 pattern with better
   manners.
5. **"Measure first" as a way of postponing the fun.** R0 is ~4 tickets with nothing flyable; the
   project's own record is that measurement stages stall. Cap it, and put #1231's real lifting
   hull inside it.
6. **A fifth numbering system becoming wallpaper.** findings/02/04 already warn: *"25 open tickets
   describing a future game is how a tracker becomes wallpaper."* §5.8 is honest that it is a
   proposal, but the plan should end with the actual surgery — which of #1336, #1231, #1107,
   #1108, #1109, #1140, #1141, #1210, #551 gets which R-number, and what gets closed as
   superseded. Deferred tracker surgery means the report's value decays within a week.
7. **No revert policy.** If R1 lands and the game is worse, the rollback is "revert six family
   commits and 27 band files". The difficulty knob *is* the revert policy; without it the plan
   has no way to admit a mistake cheaply.
8. **R1 as one unreviewable wall.** The plan already says it is "the largest single stage by
   touched files and the most boring to review" and then doesn't bound it. Say: 6–8 family
   commits, each with its own polar diff and SM/L-D delta in the body, each re-deriving its own
   bands with the reason in the case file.
9. **#1353's unanswered half has no owner.** The report correctly refuses to make it the spine,
   then leaves "which laws are def-shaped and which are geometry-derived" as prose. That is a
   ticket with an owner and a date, or it is a High-priority tracking thread that will sit open
   exactly like #551 has since 2026-11-01.

---

## One section I would add

**"What each stage does to the airframes — and to the player."** A per-stage before/after table
for `skiff_trim`, `xr2`, `spaceplane`, `heavy_asp` and the proposed chined lifting hull:
L/D, cruise speed and AoA, `BodyCdA`, `SM`, required trim, available authority (once it is
printed), phugoid/short-period damping if it exists, whether `res/ships/README.md`'s design row
still holds, and which switch turns the stage off. Seed it with the baseline rows already in this
review (they are measured, not invented).

Why this one: it is the section that answers the report's own §8 open questions with numbers
instead of asking the owner to guess. §8.1 ("how much should a stack of cylinders lift?") and
§8.2 ("damping before or after coverage?") are both settled by the `heavy_asp` column — a naive
rollout gives an unwinged stack `CLa −42 m²/rad` and `SM −10.9 m` and walks its AoA to 45°, so
cylinders get near-zero and the damping law lands first. It also forces the design point to be
re-authored in the same change as the physics, which is the whole reason `res/ships/README.md`
exists, and it makes the difficulty switch non-optional once the table shows how far the numbers
move.

---

## How these claims were checked

Tree `04fdb411`, working tree otherwise clean. `nice -n 19 make -j16 test` — green (~20 s warm).

Coverage probe: scratch catalogues `tmp/aero_review/parts_hl04.json` and
`tmp/aero_review/parts_hl065.json` (copies of `res/data/parts.json` with `body_lift` set on every
non-surface def except `liftbody_4m`; **no** drag re-fit, so the pair rule is deliberately
violated and the numbers are an upper bound on the cliff), fed through the game's own `--parts`
flag. Rows: `--startship <ship>,res/ships/<ship>.json,Kerbin,flying-cruise --time-accel 1
--drag-log --no-paint`, `--sim-steps 1500` for `xr2`/`skiff_trim` (last 14 rows), `--sim-steps
400` for `heavy_asp`. Extractor: `tmp/aero_review/cols2.py`. Perf probe: `/usr/bin/time` on the
same 400-step `heavy_asp` run — 2.21 s baseline, 1.95 s and 2.01 s with coverage; inside noise at
51 parts.

The `heavy_asp` pad-launch probe (asparagus on `pad`, throttle pressed) degenerated in both
catalogues (the stack lies over; AoA ~150-165°) and is **not** used for any claim above except
the observation that `CLa −43.6 / SM −3.0` appeared where baseline prints `CLa 0.00 / SM -`.
Anyone repeating the stability claim should use the `flying-cruise` bed as above.

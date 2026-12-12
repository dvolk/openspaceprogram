# Design critique — ship-anchored bubble frames (#1512 proposal)

Reviewer: skeptical senior engine architect. Scope: DESIGN judgment, not
line-by-line fact-check (a separate pass owns that). Read: the proposal
README, DESIGN.md, docs/physics.md, reports/building-frames2026_11_15, and
enough source to ground the load-bearing claims (frame.h, frame.cpp
`GetPositionRelTo`, vehicle.cpp `comStateIn`/`gapTo`/`partPoseRelTo`,
game.cpp `updateProximity`, physics.h origin seam). Tracker state checked:
**#1512 and #1513 are both CLOSED `dropped`** — #1513 rolled back to
`4c490b24` (master), work preserved on `archive/1513-floating-origin` and the
current `wip/1513-visual-pick` branch; #1512 "parked until a precision
approach is chosen."

## Recommendation: **NARROW-SCOPE**

The core insight is right — *localize the source of the big numbers, not each
consumer* — but the proposed instantiation (a dynamic, conic-anchored,
free-fall Frame node per ship cluster) is the wrong shape for **ships**, is
aimed at a requirement the product has explicitly parked, and does not even
deliver its headline promise ("every consumer smooth without patches") for
the consumers that matter most. Land the verified offset + render/pick fix,
close the cross-hull leak class with a small local-chart differencing
discipline, and keep the bubble design as a documented endgame for when
distant AI clusters or interstellar are actually scheduled. Do not build the
6-stage plan now.

The rest of this file answers the six questions and ends with a prioritized
change list.

---

## Q1 — Right fix for the leak class, or a problem the game doesn't have yet?

**Both, in different parts.** The leak class is real; the *urgency* is not.

- The ULP wall only bites at ≳1e12 m. Every shipping situation in DESIGN.md
  "Have" — planets, moons, stations, the Venus platform, runways — lives
  inside a body SOI where frame coords are ~1e7–1e10 m and ULP is sub-mm.
  The confirmed repro (#1511) is on `oort`/`interstellar` **dev beds**, not
  gameplay locations. The one place real play touches the wall is a slow
  off-rails relative operation in interplanetary space (~4.5e12 m, v* ≈
  0.088 m/s): borderline for cm/s docking approaches, irrelevant for normal
  m/s EVA. Coast is on rails (analytic, immune).
- DESIGN.md lists interstellar as **Speculative** ("would need floating
  origin physics") and cities/AI-ships as **Speculative**. The "distant AI
  ships" requirement the proposal leans on (#1512) was **dropped/parked by
  the user's own tracker**, not scheduled. So the plan's product justification
  rests on a parked feature plus a speculative endgame.
- The leak class *is* genuine and open-ended in principle (IVA, docking MFD,
  science, AI each add cross-hull readers). That argues for a structural fix
  **eventually**. It does not argue for paying the full lifecycle cost now,
  before any of those consumers exist.

**Verdict:** right direction, premature as a 6-stage build. This is
speculative foundation work dressed as a bug fix. The bug that is actually
confirmed (player-cluster radial stiction + the ladder leak) has a much
cheaper fix that is already 90% built on the branch.

## Q2 — Cost/risk vs benefit; simplest thing for the ACTUAL requirement

**The plan's value proposition is inverted.** Stages 1–3 deliver precision
for the *player cluster in deep space* — a dev-bed-only scenario today.
Stage 4 (multi-cluster, per-bubble Bullet worlds) is the *only* stage that
delivers the stated requirement (distant AI ships live in different places),
and it is the expensive one that challenges the `PhysicsEngine` singleton.
If Stage 4 is unaffordable, the whole plan collapses to "fix dev beds +
speculative interstellar," which is not what #1512 asked for.

**The actual requirement decomposes more cheaply than the report admits:**
"AI ships leave rails, thrust, fly atmospheres, dock, land." Note that
*atmosphere flight, docking, and landing all happen inside a SOI*, where
coords are already small and the existing machinery already works. The only
hard parts are (a) thrusting/coasting off-rails in deep space and (b) several
live clusters at once.

- **(a) does not need Bullet at all.** A ship thrusting in deep space can be
  propagated analytically as patched-conic burn arcs (the game already has
  maneuver nodes and a transfer planner). Analytic propagation never
  accumulates rounding at any distance. It only needs Bullet when it
  *interacts* — and interaction means inside a SOI or near another hull.
- **(b) does not need per-bubble worlds.** Distant clusters by definition do
  not interact with the player. You can time-multiplex ONE world across
  clusters (re-anchor the origin per cluster; deep-space clusters carry no
  terrain colliders, so re-expression is cheap), or step distant clusters
  analytically between visits. No singleton refactor.

**Simplest thing that could work:**
1. Land the verified #1513 offset + render/pick fix (player cluster smooth).
2. Close the cross-hull leak class with ONE local-chart differencing helper +
   a boundary discipline (see Q6). The class is small and enumerable:
   `gapTo`, `partPoseRelTo`/`partWorldPose` cross-frame, the docking merge,
   `applyLadder`/`hatchPose`. All are same-frame or near-common-ancestor
   differences that can be taken in a local chart instead of root space.
3. Distant AI: analytic burn arcs in deep space + un-rail into existing SOI
   machinery on arrival; per-cluster offset (or world time-multiplexing) only
   when two hulls actually interact far out.

This meets the requirement at a fraction of the cost, with no dynamic frame
lifecycle, no save/load of dynamic nodes, no driven-gate audit, no multi-world.

**Is the complexity justified?** Not now. The bubble's defining feature — an
*accelerating, co-moving conic anchor* — buys nothing for ships that a static
inertial offset doesn't (Q5/Q6), while costing lifecycle, −A correctness,
re-fit churn, and re-anchor snaps. Buildings need the co-moving anchor because
a **deck must be static**; ships have no deck. The report generalizes the
#850 mechanism past the reason it exists.

## Q3 — Fit with the existing architecture, or square peg?

**Mostly square peg, with one genuinely natural piece.**

- *Natural:* generalizing the driven gates from `building != nullptr` to
  `driven_tick != nullptr` (friction 1) is a clean improvement — today
  `isNonInertial()`/`getNonRotFrame()` (frame.h:118/124) conflate "driven" with
  "building," which is already a latent smell. Do this regardless.
- *Square peg:* the tree is **load-once** ("nothing ever deletes these",
  frame.h:18). `ship->frame`, `rail_epoch`, and the save/load discipline
  (buildings re-instantiate by id) all rely on node stability. Dynamic
  creation/retirement introduces: dangling-pointer safety on retire, "no hull
  mid-hop" safe points, save/load of dynamic nodes, and a creation hook on the
  wake/unrail path that doesn't exist (`soiTarget` only descends into existing
  children). Each is real complexity the building precedent never paid.
- *Where it balloons:* **Stage 2** is a grab-bag of the six hardest integration
  problems (lifecycle + docking/staging across bubbles + warp parking +
  save/load + UI composition), each with frame assumptions written for
  load-once nodes. It is not "independently verifiable" as a unit; it is where
  the schedule goes to die. Docking merge momentum bookkeeping and warp
  park/wake compose through huge parent coords (Q5) — the very thing the
  bubble was supposed to avoid.
- *Mitigation the report misses:* bubbles need not be persisted as nodes.
  Save anchor conic elements + local pose; re-mint on load (re-fit from saved
  state). That removes the save/load-of-dynamic-nodes problem entirely. But it
  doesn't remove retire-safety or the creation hook.

**Verdict:** the driven-gate generalization fits; grafting dynamic ship
bubbles onto a load-once building tree fights the tree's core invariant.

## Q4 — Is the staged plan sound?

- **Stage 0** (audit + pins + numbers) is cheap and valuable. Do it regardless
  of the recommendation — it de-risks *any* approach.
- **Stage 1** is a genuine spike for the single player cluster (one world), so
  it does not secretly depend on Stage 4. *But* it cannot be built without at
  least a provisional lifecycle/ownership decision (creation hook, who owns
  the bubble), which Stage 2 then "hardens" — expect rework of Stage 1's
  factory in Stage 2. The independence is softer than claimed.
- **Stage 2** is overloaded (see Q3). Split it or defer it.
- **Witness gaps:**
  - *Re-anchor snap magnitude is never measured.* S5's witness is "tripwires
    silent," but `continuityTol` (frame.h) scales with |p|: at 1e17 the
    tolerance is `kContinuityRel·1e17 = 1e5 m`. **A silent tripwire at
    interstellar tolerates a 100 km discontinuity.** "Tripwires silent" is
    near-meaningless as a smoothness witness at distance. The real witness
    must be local-motion continuity (`posl` tracking v·h) AND an explicit
    per-hop position-jump measurement. This is the plan's biggest verification
    hole.
  - *Performance:* no witness for per-tick driven-frame cost + `soiTarget`
    child scan with many bubbles, or conic re-fit cost under burn.
  - *Real-display vs offscreen:* the report correctly notes offscreen did not
    reproduce the stepping. Good — but #1513 was abandoned once for "residual
    visual stepping that every CPU-side quantity logged smooth." That history
    says the render path has precision traps (float casts, cancellation order)
    that a frame-local fix does not automatically cure. Budget for it; don't
    assume "small frame coords ⇒ smooth picture."
  - *Save/load migration:* round-trip of dynamic nodes (or re-mint) unpinned.

**Verdict:** ordering is roughly right, Stage 0/1 are sound as spikes, but
Stage 2 is a tarpit and the witnesses miss the one number that decides whether
the design works (hop snap).

## Q5 — Physical / design correctness risks

- **Free-fall anchor + tides:** correct in principle; `GetFictitiousAccel`'s
  −A term (frame.h) already handles it, tidal drift at oort is glacial. No
  flaw. `gravity_center ~1e15` direction differencing survives double rounding
  (friction 7 analysis holds).
- **Non-rotating chart:** no Coriolis — good for EVA/RCS. Fine.
- **The conceptual flaw — quantization is relocated, not eliminated.** The
  bubble makes coords small *between* lifecycle transitions. At **every**
  transition (create, re-anchor, retire, sibling hop, warp park/wake) the state
  composes through parent/root coords and inherits the parent ULP:
  - `GetPositionRelTo` = `(root_pos − relTo->root_pos)·root_orient`
    (frame.cpp:18) — a difference of two huge numbers.
  - Re-anchor under burn: a ship at 1 g exits a 10 km bubble in ~45 s; each
    re-anchor injects up to ~ULP(parent) position error — **0.125 m at oort,
    16 m at interstellar**. For cm-scale ladder/docking precision that is a
    visible glitch every ~45 s of hard burn, and at interstellar it is
    catastrophic. The report calls the sibling-hop snap "one-time, probably
    not visible" — but re-anchoring under burn is *recurring*, not one-time.
  - Warp park/wake: members park to conics composed about the body at 1e17 →
    the parked elements carry ~16 m position error → wake teleports the ship
    16 m. Buildings never hit this (they're near bodies).
  - **Contrast the offset:** a within-frame `shiftWorld` is a pure translation
    `new_local = old_local − Δ` with both operands small → error ~ULP(local)
    ~1e-12 m, *never* ULP(parent). The offset is strictly more precise at
    rebase than the bubble's re-anchor.
- **Conic re-fit churn:** fitting an osculating conic to a state under thrust
  diverges immediately (thrust continues) → exit soon → re-fit → churn. The
  "smooth by construction" promise degrades to "smooth between hops, with a
  parent-ULP snap at each hop."
- **`gapTo` is not fixed by the bubble (load-bearing).** `gapTo`
  (vehicle.cpp:9081) walks to the **root** and composites *both* hulls there
  via `comStateIn` → `switchFrameState` (root-space law). Two hulls in the
  *same* bubble still get a root-composed gap → quantized at 1e17. The
  report's headline "every consumer becomes smooth without being patched" is
  **false** for `gapTo` and every consumer that lifts to a common ancestor
  (orbit elements, `inTerrainBand`, cross-frame `partPoseRelTo`). The report's
  friction-6 hand-wave ("relative error ~1.6e-16 ⇒ elements fine") is exactly
  wrong for differencing: 1e-16 relative of 1e17 is ~10 m *absolute* — fine for
  a semi-major axis of 1e17, fatal for a 5 m docking gap. These consumers need
  local-chart differencing **with or without** the bubble.

**Verdict:** no flaw in the free-fall physics; a real flaw in the precision
story. The bubble trades continuous stiction for discrete transition snaps
whose size is the parent ULP, and it does not fix the ancestor-lifting
consumers at all.

## Q6 — Alternatives the report under-weighted

- **KSP is mis-cited as precedent.** The report says "KSP's own approach
  (floating origin + Krakensbane + per-vessel packing) is essentially this
  design." It is not. KSP uses a **pure-translation floating origin** around
  the active vessel (no per-vessel accelerating frame node, no fictitious
  forces), Krakensbane to keep *velocities* small (irrelevant here — velocities
  are ~1e2–1e5 m/s, ULP ~1e-11, never the bug), and **packs distant vessels to
  analytic rails**. That is essentially **#1513 + rails**, which the report
  *rejects as primary*. The bubble is *more* than KSP does; the extra machinery
  (conic anchor, −A, dynamic frames) has no KSP precedent. The precedent
  argument actually supports the narrower fix.
- **Materially simpler design (recommended):** keep ONE world with a
  cluster-anchored **inertial** offset (already built, no −A needed because the
  origin doesn't accelerate between shifts), plus a **boundary discipline**:
  cross-hull pose differences are taken in a shared local chart (Bullet-local
  when same-world, or origin-relative / nearest-common-frame), never by
  differencing two root-composed absolutes. One helper + an assert closes the
  class. This is simpler *and* more precise than the bubble (Q5).
- **Analytic burns for distant AI** (Q2): removes the deep-space Bullet need
  entirely; un-rail only on interaction, inside SOI where coords are small.
- **Velocity-only Krakensbane:** irrelevant — velocities never quantize.
- **Accept rails for distant ships:** the honest fallback the report names;
  combined with analytic burns it is not even a compromise for most AI
  behavior.

The report under-weights all of these because it frames the choice as
"per-consumer whack-a-mole vs. structural bubble." The real choice is
"per-consumer patches vs. **one differencing discipline** + offset" — the
latter is structural too, just far cheaper, and it is the part the bubble
*still needs* (Q5, `gapTo`).

---

## Prioritized changes to the plan

1. **Re-scope to the confirmed bug now (NARROW-SCOPE).** Land the verified
   #1513 offset + render/pick fix to master. Fix `applyLadder`/`hatchPose` via
   a local-chart differencing helper. This closes #1511's player-visible
   symptoms at minimal cost.
2. **Redirect Stage 0's audit to enumerate the cross-hull differencing class**
   (`gapTo`, `partPoseRelTo`/`partWorldPose` cross-frame, docking merge,
   ladder/hatch) and adopt ONE boundary discipline: *cross-hull differences in
   a shared local chart, never root-composed absolutes.* Add an assert/comment.
   This is needed with or without bubbles and is the real class fix.
3. **Keep the driven-gate generalization** (`driven_tick != nullptr` for
   `isNonInertial`/`getNonRotFrame`, building-specific readers stay keyed on
   `building`). It is a clean improvement independent of bubbles.
4. **Defer the bubble factory/lifecycle (Stages 1–4)** until distant AI
   clusters or interstellar are scheduled. Preserve this report + the README
   as the documented endgame; reopen #1512 then.
5. **If the user insists on building now:** time-box Stage 0+1 as a spike with
   a kill criterion, and FIX the witnesses first:
   - Add a **per-hop position-jump measurement** to S5 (do not trust
     "tripwires silent" — `continuityTol` tolerates ~1e5 m at 1e17).
   - Make bubbles **large** (≳1e8 m) and handle within-bubble drift with
     `shiftWorld` (pure translation, ~1e-12 m error); re-anchor ONLY at regime
     transitions where a parent-ULP snap is acceptable. This hybrid is the
     only version whose precision story holds — and it is "offset with a frame
     wrapper," which is the point.
   - Pin **real-display** smoothness (offscreen lied before) and a
     **performance** witness (driven-frame + child-scan + re-fit cost).
   - Save bubbles as **anchor elements + local pose, re-mint on load** — do not
     persist dynamic nodes.
   - Split Stage 2; it is six hard problems masquerading as one stage.
6. **Correct the README's two overclaims** (for the record, not by editing it
   here): (a) "every consumer smooth without patches" is false for
   ancestor-lifting consumers (`gapTo`); (b) "KSP's approach is essentially
   this design" is false — KSP is offset + rails, not per-vessel accelerating
   frames.

## Reflection (how the project could make this easier)

- frame.h names its load-once invariant in a comment but not its *precision*
  invariant. A named, assertable "frame-local coords stay below the ULP budget
  for the operations performed here" would have made the offset-vs-bubble
  trade obvious earlier.
- The cross-hull differencing discipline lives nowhere; `gapTo` lifting to
  root is an implicit choice that silently re-quantizes. A single
  `relPose(a,b)` helper with a documented local-chart contract would turn the
  "open-ended leak class" into a closed, grep-able one.
- docs/physics.md is excellent and already contains the ULP budget and the
  offset traps; the proposal would have benefited from treating §7's
  "per-cluster origins OR keep distant hulls on analytic rails" as the live
  fork it is, rather than committing to the frame-node branch.

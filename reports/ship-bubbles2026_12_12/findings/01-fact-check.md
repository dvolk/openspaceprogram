# 01 — Fact-check of README §4 / §5 against `wip/1513-visual-pick` (HEAD 96643b9f)

Research-only pass, 2026-12-12. Every verdict below was read in the source, not
taken from the report. Line numbers are from the checked-out branch.

## Per-claim verdicts

### §4 — "What already exists"

| # | Claim (report cite) | Verdict | Evidence | Note |
|---|---|---|---|---|
| 4.1 | `Frame` fields: parent/children, soi, driven_tick, SetDrivenState, root_pos/vel/orient/accel, gravity_center, omega_total, GetFictitiousAccel, switchFrameState/Spin, GetPositionRelTo/GetVelocityRelTo (frame.h) | CONFIRMED | frame.h:20-92 (fields), 96-101 (SetDrivenState/rel helpers), 143-152 (GetFictitiousAccel), 206-208 (switchFrameState/Spin decls) | All present, spelled as claimed. |
| 4.2 | `Frame::UpdateOrbitRails` (frame.cpp:172): parent-first walk; driven_tick writes state via pose law then clocks children; pure f(time) | NUANCED | frame.cpp:146-179 (definition at **146**, not 172); driven branch 148-157; rail_time=time at 147 | Behavior exactly as described; the line cite is wrong (172 is inside the rotating branch). |
| 4.3 | `buildingorbit::stateAt`: propagateKepler + a = −mu/r³·p + attitude; anchor-law template | CONFIRMED | buildingorbit.h:85-107; a at 95; SkyFixed+spinRate=0 gives orient=I, omega_own=0 (56-63, 96-105) | Eccentric allowed: the circular-orbit assert (99-101) fires only for BodyFixed. SkyFixed spin-0 is a valid free-fall anchor law. |
| 4.4 | `attach_bubble_frame` (buildings.cpp:474): mints Frame, body=host, soi=bubble_km*1000, driven_tick, hangs off poseFrame, pre-clocks t=0 | CONFIRMED (with caveats) | buildings.cpp:474-493: body=hb 479, soi 482, rail_time=parent's 486, driven_tick 488, children.push_back 489, tickFrame(0.0) 492 | Also sets `building=sp` (481) and `rot_frame=hb->rot_frame` (480) — the report omits these. `building=sp` is exactly what makes today's gates fire; a ship bubble cannot set it. Static fn, takes StaticBuilding* — pattern reusable, function not directly callable. The t=0 pre-clock is load-time only; a runtime mint must copy parent rail_time AND pre-clock at the CURRENT instant or moveToFrame's epoch assert (vehicle.cpp:8904) fires. |
| 4.5 | `Vehicle::moveToFrame` (vehicle.cpp:8889): switchFrameState/Spin, placeShip, continuity tripwires with continuityTol scaling (#489) | CONFIRMED | vehicle.cpp:8889-8990; switchFrameState 8921, placeShip 8913, tripwires 8938-8960, switchFrameSpin 8973 | See missed fact I: at 1e15 posTol = 1e-12·1e15 = 1000 m — the tripwire is too loose to witness a 0.125 m snap. |
| 4.6 | `soiTarget`/`switchFrames` (vehicle.cpp:8990/9034): descend nearest child, exit to parent past soi+soiMargin; hysteresis min(kSoiMargin, soi/10) | NUANCED | soiTarget at **9001** (not 8990), exit 9002-9004, descent 9006-9017; soiMargin 8996-8998; switchFrames 9034-9045; kSoiMargin=10e3 constants.h:18 | Behavior confirmed; soiTarget cite off by 11 lines (8990 is inside moveToFrame). |
| 4.7 | `goOnRails`/`leaveRails`/`railAdvance` (9157/9306/9327): park to conic in getNonRotFrame(), frozen-rails for grounded, wake hops via switchFrames; railAdvance asserts omega_total==0 and an inertial BODY node | NUANCED | goOnRails 9157 (inertial=getNonRotFrame() 9173, mu=inertial->body->mu 9298, frame=inertial 9216); leaveRails 9306 (switchFrames 9324); railAdvance 9327 (asserts 9330, 9334) | Cites exact. But railAdvance asserts only `frame->body != nullptr` (9330) and `omega_total==0` (9334) — a ship bubble with body=host and spin 0 satisfies BOTH. Nothing actually enforces "body node"; the comment (9331-9333) states the intent, the asserts cannot distinguish a bubble. |
| 4.8 | `Game::updateProximity` (game.cpp:2149): wake/park by radius, warp capped below kRailsWarp while any hull live; cullFarDebris airborne-only | CONFIRMED | game.cpp:2149-2277; wake 2174-2186, park 2187-2200, cap 2228-2245 (rails_floor=kRailsWarp−1); cullFarDebris 2282+ skips canRail() hulls (2305); kRailsWarp=11 game.h:60 | As described. |
| 4.9 | `PhysicsEngine::origin`/`shiftWorld`/`physicsOrigin()` seam, commented "per-cluster (#1512) swaps the source here" | CONFIRMED | physics.h:63-64 (origin, shiftWorld), 131-135 (comment + physicsOrigin); physics.cpp:545-568 | Comment verbatim at physics.h:133. |
| 4.10 | `--eva-trace` on the wip branch; `posl` is the origin-relative readout | CONFIRMED | tick.cpp:660-676; posl printed from RAW Bullet COM (669 comment: "p - origin would re-quantize") | Bullet poses are stored origin-relative, so raw Bullet COM IS origin-relative. Branch confirmed: git HEAD 96643b9f on wip/1513-visual-pick. |

### §5 — frictions

| # | Friction | Verdict | Evidence | Note |
|---|---|---|---|---|
| 5.1 | isNonInertial() = `rotating \|\| building != nullptr` (frame.h:118); getNonRotFrame() walks to parent only for rotating/building (frame.h:124); a driven non-building bubble gets no −A and is returned as itself → goOnRails fits a conic about the bubble origin with the body's mu | CONFIRMED | frame.h:118 exact; getNonRotFrame 119-131 (returns `this` at 130); applyGravity gate vehicle.cpp:3791; goOnRails 9173-9178, 9216, 9298; railAdvance propagateKepler(frame->body->mu) 9345 | Both consequences real. EXTRA: if a conic were ever fit in bubble-local metres, railAdvance's end tests (9362-9380) misfire FIRST — r=|rail_pos|~10 m < seaLevelRadius → RailEndGround "lands" the ship on the planet radius in bubble axes. The wrong-conic coast is not even reached. The "needs an audit" uncertainty is justified — concrete misfiring readers found, see Missed B. |
| 5.2 | "nothing ever deletes these" (frame.h:18); tree load-once; ship->frame/rail_epoch rely on node stability; save/load of dynamic nodes uncertain | NUANCED | frame.h:17-19 comment exists; BUT terrain.cpp:48-49 (~TerrainBody deletes frame/rot_frame) and terrain.cpp:52-66 (~StaticBuilding detaches from parent->children THEN deletes the bubble) | Deletion DOES exist at teardown; the comment is a runtime statement. ~StaticBuilding is a retirement precedent (detach-then-free). Save/load uncertainty is real and concrete: SavePose carries only `rotating` + building id (save.cpp:443, 512); resolvePoseFrame (save.cpp:585-596) knows only building bubbles or body rot/inertial nodes — a dynamic ship bubble has NO save representation. |
| 5.3 | No dynamic creation hook; soiTarget descends only EXISTING children; creation must hook leaveRails→switchFrames | CONFIRMED | soiTarget vehicle.cpp:9006-9017 (loops frame->children); resolve_frame_by_soi 235-249 same; Frame minted only at load: system.cpp:1979, 2066; buildings.cpp:476; leaveRails→switchFrames 9324 | Also needed: spawn (vehicle.cpp:815, 970) and load paths bypass leaveRails entirely; and an already-live ship drifting far needs a per-tick check — switchFrames runs every tick for off-rails hulls (tick.cpp:588), a natural hook. |
| 5.4 | One global PhysicsEngine; groundRay/debug drawer/picking/create_physics assume singleton; multi-world a big lift | CONFIRMED | physics.cpp:21 `PhysicsEngine *physics;` global; create_physics 137-138 news exactly one; one dynamicsWorld member physics.h:84; free fns delegate (physics.cpp:545-568 etc.); syncWorldFrame places ALL bodies' statics into the one world (game.cpp:2083-2085) | As described. See Missed E for an additional single-world assumption (origin re-anchor skips hulls outside worldFrame). |
| 5.5 | Sibling-bubble hops pass through huge parent coords; one tick of quantization; continuityTol already scales | CONFIRMED (with caveat) | soiTarget exit-to-parent vehicle.cpp:9002-9004; descent next tick; continuityTol frame.h:172-177; posTol vehicle.cpp:8938 | Mechanism confirmed. Caveat: at 1e15 posTol≈1000 m, so the tripwires cannot witness the 0.125 m snap — "keep them silent" is a weak witness at distance (Missed I). At the Kerbol root frame parent==nullptr, so there is no exit at all — a bubble there must be created, not hopped to. |
| 5.6 | Conic/UI readers (orbit map, AP/PA, porkchop, maneuver nodes, HUD prograde, inTerrainBand, computeOrbitElements) read a body-centred conic; must compose via comStateIn(getNonRotFrame()) | CONFIRMED | gameui.cpp:1426 (surface map ground track); gameui_map.cpp:459, 948, 1267; transferplanner.cpp:31; guidance.cpp:459; tick.cpp:875 (HUD inc); vehicle.cpp:3916-3920 (lossTick), 8566-8569 (Slew prograde/normal/radial), 9103-9106 (inTerrainBand); render.cpp:140-156 (HUD conic) | All lift via getNonRotFrame + comStateIn + body->mu, so generalizing the gate keeps them working on composed state. Element sensitivity at 1e17 (~1.6e-16 relative) is plausible but unverified — the report honestly flags it as needing a numerical check. |
| 5.7 | gravity_center=−pos ~1e15; applyGravity pp−gravity_center: no catastrophic cancellation, direction/magnitude smooth; tidal survival at 1e17 probably yes | NUANCED | SetDrivenState frame.cpp:143 (gravity_center=−pos), root_accel 136-141; applyGravity vehicle.cpp:3782; tq_log 6543; strutGain 5702 | No catastrophic cancellation (relative error stays ~1e-16), BUT pp−(−pos) = pp+pos ADDS metres to ~1e15/1e17: pp rounds onto pos's ULP grid. Per-part gravity direction quantizes to ULP/r; at 1e17 (ULP 16 m) part offsets <8 m vanish from b1b2 entirely — the per-part tidal lever quantizes. COM-level force is smooth; "direction/magnitude smooth" is true only at the ~1e-16 relative level. The "~1e-13 rad" tidal direction estimate corresponds to a ~10 km baseline at 1e17, not a hull-scale one. |
| 5.8 | Warp: at kRailsWarp only conics step, off-rails hulls freeze; buildings' frozen-rails parking reusable; bubble origin keeps propagating | NUANCED | tick.cpp:544-570 rails-warp branch; UpdateOrbitRails at rails warp 542; BUT assert(s->onRails) 557-558; cap game.cpp:2228-2245; isGrounded false in a non-rot non-building frame vehicle.cpp:9128-9146; goOnRails frame=inertial 9216 | Off-rails hulls at rails warp don't merely freeze — debug builds ABORT on the assert; the invariant is held by updateProximity's cap. Buildings' frozen-rails parking is NOT directly reusable: a ship in a ship bubble is never "grounded", so goOnRails parks it on a conic in the BODY node and reparents it OUT of the bubble (9216). The bubble origin does keep propagating (542); wake re-enters via leaveRails→switchFrames. Also railAdvance's soiTarget(skipSameBody=true) (9355) skips same-body children, so rails never hop INTO a ship bubble — re-entry is only the wake path. |
| 5.9 | Docking = join target frame; merge written for same-frame hulls; staging inherits the bubble | CONFIRMED | dockSituation OtherFrame gate vehicle.cpp:7143; absorbShip rigid rebase of B's frameS into A's S 7205-7240 (same-frame assumption); extractSubtreeAsShip `nv->setSoi(frame, t)` 7466 ("same frame/home/sun: the split is local") | Cross-bubble dock needs reparent-before-merge, exactly as the report says. Momentum bookkeeping reads frame-coordinate velocities — valid only same-frame. |
| 5.10 | driven_tick generic enough for a future N-body anchor; plan doesn't design for it | CONFIRMED | frame.h:86-92 (std::function hook); frame.cpp:148-157; second caller system.cpp:38-41 (updateChain, solar-day measure); DESIGN.md "Speculative" lists N-body | Hook is law-agnostic. Note updateChain clocks only the parent chain — a bubble law must stay pure f(t) and parent-first (the template is). |

### Load-bearing claims 1-10 from the task brief

Claims 1-9 map to frictions 5.1-5.8 and §4 rows above; all verified there.
Claim 10 (same-vehicle vs cross-vehicle differencing):

| Claim | Verdict | Evidence | Note |
|---|---|---|---|
| Cross-hull hang law `hold − pos` differs two independently rounded frame-absolute numbers | CONFIRMED | eva.cpp:158 (ladderSegment: `ladderPart->owner->partPoseRelTo(ladderPart, frame /*kerbal's*/, p, r)`), 309 (`kLadderP * (hold - pos)`); hatchPose 326-340 uses `cap->owner->partWorldPose` (331); partPoseRelTo vehicle.cpp:8851-8858 composes through root space; comPos 1903-1906 = Bullet COM + physicsOrigin() (~1e17) | Ship's ladder pose and kerbal pose are independently rounded on the absolute grid; the difference carries up to ~ULP error that changes as either hull moves. Still broken on this branch, as the report says. |
| Same-vehicle differences (partPos(p) − com) "cancel ULP and are fine" | NUANCED / partly WRONG | partPos vehicle.cpp:2863-2866 → partWorldPose → frameS 1894-1901 (`bodyPos += physicsOrigin(); pos = bodyPos - rot*pOrigin`); thrust arm `partPos(p) - com` 3871-3873; RCS nozzle lever 6217; gravity lever `pp - com` 3789; partVel 2885 | The SUBTRACTION is Sterbenz-exact, but both operands were already rounded on the absolute grid when computed (frameS adds origin then subtracts a metre-scale offset). Levers therefore carry up to ULP/2 error: ~0.06 m at oort (cm-level torque ripple on metre levers), 8 m at interstellar (levers destroyed). Translational force (F/m) is unaffected — which is why the measured accel fit was identical on every bed. "Fine" holds for translation, NOT for torque at 1e17. This strengthens the bubble case (bubble-local levers become exact) rather than weakening it. |

## Missed facts (would change the plan)

A. **Hard render asserts on the gate.** render.cpp:147 and render.cpp:815-816
   assert `ship->m_parent->frame == ship->frame->getNonRotFrame()`. A ship
   bubble must (i) have the gate generalized and (ii) hang DIRECTLY under the
   body's inertial node, or the HUD update / orbit-plane draw abort on the first
   frame. Friction 1 implies the generalization but never names these tripwires;
   they are the earliest crash a Stage-1 spike will hit.

B. **Readers keyed on `building == nullptr` as a GUARD misfire for a driven
   non-building frame** — the report's fix idea ("keep building-specific readers
   keyed on building so they do not fire") is insufficient; these fire precisely
   BECAUSE building is null:
   - vehicle.cpp:5666-5676 `groundContact`: analytic terrain fallback runs when
     `frame->building == nullptr`; in a deep-space bubble it computes
     `GetTerrainHeight(normalize(bubble-local metres))` and
     `dist = |from| − planetRadius` → large NEGATIVE distance reported as ground
     contact to the gear/leg loops.
   - eva.cpp:87-91 `groundAltAt`: `|pos| − terrainHeight(normalize(pos))` ≈
     −6e5 m in a bubble → `settleContact` (125-126) and `updateContact` (136-140)
     read **grounded = true in vacuum** → EVA_GROUND mode in deep space.
     `inStationBubble`/`onDeck` (eva.cpp:53-54, 78-79) are both false for a ship
     bubble, so nothing shields this. `groundUp` (eva.cpp:82-85) =
     normalize(comPos()) → wrong "up" for jumps/radial.
   - game.cpp:1780-1783 EVA spawn `upDir = normalize(capCom)` unless on a
     building deck — bubble-local capCom gives a nonsense vertical.
   - render.cpp:379 `focusLocalVertical` and 416 `deckPitchLimit` key on
     `building != nullptr` for local-vertical camera; a ship bubble falls back
     to normalize(local COM).
   These are the concrete "driven ⇒ building" audit items friction 1 flags as
   uncertain; several need a `driven` exclusion, not just a building key.

C. **goOnRails reparents OUT of the bubble; retirement accounting must compose
   railed poses.** vehicle.cpp:9216 sets `frame = inertial` for a non-grounded
   park, and railAdvance's soiTarget(skipSameBody=true) (9355) never hops back
   into a same-body bubble. A railed member physically inside the bubble has
   `frame == body node`, so an "is the bubble empty?" test that walks member
   frame pointers will retire a bubble with parked members inside it. Retirement
   must compose railed hulls' positions (railRootState / comStateIn) into the
   bubble, or park members frozen-in-bubble explicitly.

D. **Rails-warp is an assert, not a freeze.** tick.cpp:557-558 aborts debug
   builds if ANY hull is off-rails at `time_accel >= kRailsWarp`. The invariant
   is maintained solely by updateProximity's cap (game.cpp:2228-2245). A bubble
   with live members must park them or hold warp below 11 — friction 8's
   "off-rails hulls freeze" understates the enforcement.

E. **syncWorldFrame assumes all live hulls share the active ship's frame.**
   game.cpp:2063-2086: on origin re-anchor it captures/re-places ONLY hulls with
   `v->frame == worldFrame`; live hulls in other frames are skipped while
   `setPhysicsOrigin(ship->comPos())` moves the origin under them — their
   Bullet-local poses become inconsistent with the new origin. Today
   proximity/switchFrames converge frames; with per-bubble frames (even a
   transient kerbal hop out of the ship's bubble) this breaks. Stage 4 (and any
   multi-bubble Stage-2 work) must re-place EVERY in-world hull or per-cluster
   origins.

F. **Save/load has no dynamic-node representation.** save.cpp:443/512 write
   `pose.building` (id) + `rotating`; resolvePoseFrame (save.cpp:585-596)
   resolves only building ids or body rot/inertial. A quickload mid-bubble must
   re-mint the bubble (new conic fit from the saved composed state) or re-resolve
   to the body node — neither exists. Also: a runtime-minted node must copy the
   parent's rail_time and pre-clock at the CURRENT instant (attach_bubble_frame's
   tickFrame(0.0) is load-time only; moveToFrame asserts epoch equality at
   vehicle.cpp:8904).

G. **Frame deletion exists at teardown — precedent and hazard.**
   terrain.cpp:48-49 (~TerrainBody) and terrain.cpp:52-66 (~StaticBuilding:
   erase from parent->children, THEN delete). Retirement must detach from the
   parent's children vector or leave a dangling child pointer; the frame.h:17
   "nothing ever deletes these" comment is runtime-only.

H. **Same-vehicle torque levers quantize too** (see claim-10 row): frameS
   (vehicle.cpp:1894-1901) is NOT origin-invariant — it adds physicsOrigin then
   subtracts a metre-scale offset, rounding onto the absolute grid. Thrust/RCS/
   gravity levers and partVel inherit up to ULP/2 error. docs/physics.md §7
   already prescribes origin-invariant hot paths; frameS is still the
   add-then-subtract spelling on this branch.

I. **Continuity tripwires are loose at distance.** continuityTol (frame.h:172-177)
   gives posTol = 1e-12·|p0| ≈ 1000 m at 1e15, 1e5 m at 1e17. The §10 habit
   "keep the tripwires silent" cannot witness a 0.125/16 m snap — it catches
   dropped stasis terms (metres-to-km), not ULP quantization. Judge smoothness
   on posl/eva-trace, as the report also says; don't lean on the tripwires as
   precision witnesses at range.

J. **Second driven_tick caller.** system.cpp:35-65 `updateChain` (solar-day
   measure) clocks only the parent chain and calls driven_tick directly (38-41),
   setting rail_time itself. A ship-bubble law must be pure f(t) and tolerate
   partial-tree clocking (the buildingorbit template is); any stateful anchor
   (e.g. a future N-body integrator) would break this caller.

K. **Other gravity_center readers share the arithmetic.** strutGain
   (vehicle.cpp:5702, `com − frame->gravity_center`) and tq_log (6543) do the
   same metre-plus-1e15 addition as applyGravity; whatever pin friction 7 lands
   should cover all three.

L. **Terrain collision at distance is already composition-ordered.**
   terrain.cpp:75-80 placePatchCollision subtracts origin from the large
   translation before adding the anchor (#1513); collisionPlace (108-117) uses
   root-space differences (quantized at range, but terrain leaves are
   camera-gated near bodies where coords are small). Not a blocker; no action
   needed beyond keeping the ordering if worldFrame becomes a bubble.

## Bottom line

The factual basis is **sound**: every §4 mechanism exists and behaves as
described, and every §5 friction is real. Corrections needed:

- Two wrong line cites: UpdateOrbitRails is frame.cpp:**146** (not 172);
  soiTarget is vehicle.cpp:**9001** (not 8990).
- One overstatement: railAdvance does NOT assert "inertial body node" — its
  asserts (body != nullptr, omega_total == 0) are satisfied by a ship bubble,
  so the wrong-conic failure is silent (and the ground/end tests misfire first).
- "Same-vehicle differences cancel and are fine" is true for translation only;
  torque levers quantize at ULP/2 (8 m at 1e17).
- "Nothing ever deletes these" is runtime-only; teardown deletion with a
  detach-from-children precedent exists (terrain.cpp:52-66).

Real blockers vs manageable: none of the missed facts kills the plan. The
**must-fix-before-first-flight** set is A (render asserts), B (building==nullptr
guards misfiring — especially EVA grounded-in-vacuum and gear ground contact),
and the gate generalization itself (5.1). C/D/E/F are Stage-2 lifecycle work the
report already anticipates in shape but not in these specifics (retirement
accounting for railed members, the rails-warp assert, syncWorldFrame's
single-frame assumption, save representation). Friction 4 (single Bullet world)
remains the largest deferred cost, confirmed. The gravity_center arithmetic
(5.7) is safe at COM level but per-part tidal levers quantize — pin it as the
report asks, with the addition-rounding caveat above.

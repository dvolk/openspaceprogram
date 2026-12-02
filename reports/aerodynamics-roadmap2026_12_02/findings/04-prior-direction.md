# Finding 04 — the aerodynamics direction this project has ALREADY stated

Read-only survey of what is already written down about where aero/atmosphere/flight is
going, so a new programme does not re-litigate settled questions or quietly contradict a
decision. Every claim carries a file:line or an issue number. Issue states were read
2026-12-02 with `python3 utils/tea.py show <idx>` (498 open total; 63 `Topic/Aero`, 22
`Topic/Atmosphere`, 148 `Topic/Vehicle`).

Documents read in full: `DESIGN.md`, `QWEN.md`, `tmp/aero/atmosphere_flight_roadmap.txt`
(1026 lines by `wc -l`; `wo_roadmap_section.txt:5` says 1027 and is itself off by one) with its companion `atmosphere_and_flight_model.txt`, `tmp/aero/work_order.txt`
(144 lines, the 2026_11_09 short edition) plus the `work_order_2026_11_04_pm/_07_am`
archives and `wo_roadmap_section.txt`, `reports/atmo-flight-review2026_11_27/README.md`
(622 lines), `reports/atmo_roadmap2026_11_07/atmo_roadmap.md` (698 lines), the
flight-touching snapshots `hull-drag2026_11_17`, `wind-everywhere2026_11_12`,
`aerodynamics2026_09_11`, `atmospheric-drag2026_09_11`, `projected-drag2026_09_20`,
`parachutes2026_09_26`, `runway-wheels2026_11_14`, `atmosphere2026_08_25`,
`aero_worklog2026_10_29`, plus `res/ships/README.md`, `e2e/README.md`, `e2e/aoa_polar.py`,
`e2e/aero_quant.py` and the aero-relevant `Makefile` comment blocks.

**The headline: there are not one but four written programme plans, on three live
label families — `atmosphere_flight_roadmap.txt` items `N.M` plus Slices A/B/C (2026-11-05),
`atmo_roadmap.md` rungs 1-15 (2026-11-07), `work_order.txt` ladder letters `A0-A6`/`A-F`
(2026-11-09), and the 11-27 review's `P0-P3` — and the newest one (2026-11-27) was never
reconciled with anything older than it.** The 11-09 work order *did* reconcile the 11-05
roadmap: that is exactly what `tmp/aero/wo_roadmap_section.txt` is. (Two more staged plans
exist, parachutes 2026-09-26 and runway-wheels 2026-11-14; they are feature plans, not
programme plans, and §2.4 tables them.) Any new programme has to say which it is replacing.

---

## 1. The stated philosophy: realism vs playability, in the owner's own words

### 1.1 The three rules that already govern an aero programme

`tmp/aero/atmosphere_flight_roadmap.txt:31-40`:

> Three rules order the roadmap:
>
>   1. Fix the measurement before the fidelity. A wrong centre of pressure
>      or a stale warp readout makes every later tuning decision a guess.
>   2. Prefer laws that fall out of geometry and physics over per-part
>      fudges. The silhouette, the planform and the gas mix are already
>      there; use them.
>   3. Every realism feature needs a playable default or a difficulty
>      switch. "The air can hurt you" is only good if the player can choose
>      when it is allowed to.

And its closing position, `tmp/aero/atmosphere_flight_roadmap.txt:1011-1026`:

> The current model is already more explicit than most games: per-part
> silhouettes, per-surface local flow, per-wing induced drag, Mach-corrected
> slopes, gated jets and a real rotating frame. The roadmap is mostly about
> making those existing pieces agree with each other, then adding the three
> things the air is missing: motion (wind), consequences (heat and loads)
> and a surface (water and gear).
>
> The highest-leverage change is not a new force law. It is 0.1 plus 0.2:
> one honest stability readout and a bench that can prove it.

### 1.2 The acceptance test — the sharpest statement of the realism bar

`reports/atmo_roadmap2026_11_07/atmo_roadmap.md:26-28`, and it is explicitly about
the atmosphere, not the airframe:

> The stated bar is: an expert should not say **"that's nonsense"**, and should not say
> **"they're not simulating this really important thing that changes things
> significantly."**

It then splits the bar into three costs (`:32-41`) and makes the strategic claim (`:43-45`):

> | **A. form** | the equations | right physics, self-contradictory or wrong physics | cheap, one-time, permanent | yes |
> | **B. constants** | the numbers | right physics, wrong world | cheap per body, bounded by real data | yes, body by body |
> | **C. phenomena** | the ontology | a thing that exists in the world has no home in the code | expensive, unbounded | **no** |
>
> **A and B are nearly done and cheap to finish. The defensibility of this game rests on
> choosing, in advance and out loud, which C items we own and which we disclaim.**

`:46-49`:

> An expert forgives a simplification that is *named*. They do not forgive one that is
> invisible — because an invisible simplification means the model is claiming to be the
> thing it isn't, and then every readout downstream is untrustworthy.

This is the project's actual answer to "realism vs playability": **the currency is
legibility, not accuracy.** It reappears in the code conventions — the readout rule in
`tmp/aero/work_order.txt:53` ("off a DIRECTION -> dash; summed off FORCES or solved from
the BODY -> print"; "ABSENT means NO SOURCE and readouts DASH") and in
`reports/atmo-flight-review2026_11_27/README.md:421-422` ("**Honest documentation of
simplifications.** Every law's comment states what it does *not* model and links the
ticket. Rare and valuable.").

### 1.3 The authoring licence (2026-11-09) — invented numbers are allowed, unlabelled ones are not

`tmp/aero/work_order.txt:16`:

> AUTHORING LICENCE, stated 2026_11_09: this is NOT a KSP replica and not a climate model.
> Bodies already carry axial tilt KSP has none of. Inventing a value is fine WHEN IT IS
> WRITTEN DOWN with its analogy and its consequence (the #735 albedo table, #722's
> discipline, #686's datum argument). Reusing a KSP wiki row that contradicts our own light
> is not inventing -- it is inheriting someone else's inconsistency (#738).

### 1.4 The fairness law for hazards — the playability constraint on Stage 4

`tmp/aero/work_order.txt:57-58`:

> THE GAME HAS NO FAILURE MECHANIC: PartDef has no thermal or structural fields; the only
> part that ever leaves a ship is a decoupler the player pressed (game.cpp:2215-2246),
> detach exists only in the VAB. So heat would be the game's FIRST way to lose something --
> readouts first.
>
> HEAT FAIRNESS LAW: heat may only end a mission at a moment the PLAYER authored -- the
> interface aimed at, the throttle held, the parts mounted -- never silently through a coast
> they did not choose. Three surfaces: BEFORE (the band already computes q at a top), DURING
> (a visible number), AFTER (flight-profile recording 984a9d38 keeps the finding, so a peak
> is one max). NO hidden red bar (84cb9542, 00db0834) -- KSP's filling bar is the one design
> ruled out.

### 1.5 What DESIGN.md itself says about flight

`DESIGN.md` carries no aero section beyond state-of-the-project and unordered futures:

- `:8` the physics split (#1092): "Every contact and actuator law is ours and lives in a
  pin-able header: … per-part silhouette aero (src/drag.h) …"
- `:11` "atmo flying/modelling: per part flight model, layer tables, diurnal/seasonal
  surface temp, wind, gas composition, insolation, albedo."
- `:12` "Runway + landing gear: planes spawn horizontal on a RUNWAY site and taxi/take
  off/land/brake/steer on spring-damper wheels (src/wheel.h), forces on the one-body hull."
- `:33` (future work, unordered) "Other types of vehicles - propeller planes, helicopters,
  balloons, supersonic jets, spaceplanes, scramjets, dual-mode engines, what else."
- `:38` (future work) "Failure (collision, atmo stress, what else? hunger? radiation? heat?
  soft failure or part destruction?)"
- `:41` (future work) "atmo ascent autopilot, descent autopilot, orbit transfer, dock...
  (useful for e2e and ai ships)"
- `:59` (**Speculative**, not future work) "Climate, weather, humidity."
- `:25` "Good perf & no allocations in hot paths."; `:26` "Unit testing and 700+ e2e cases."

Note the asymmetry: DESIGN.md puts *weather* in Speculative (`:59`) while the 11-05 roadmap
puts day/night + wind in **Stage 1** (`:212`, items 1.2/1.3, lines 256/271) — and wind has
since shipped (#688 closed). DESIGN.md is behind the roadmap on this point, and the review
notes the same class of drift: `reports/atmo-flight-review2026_11_27/README.md:591-592`
("DESIGN.md says '700+ e2e cases'; the actual count today is **566** (189 flight)").

### 1.6 The design point for airframes is a data file, not a doc

`res/ships/README.md:3-6`:

> Every aero case used to be re-baselined after every law change, which means the suite
> was pinning incidents instead of a design. This file is the design. A law change is
> judged against these numbers, not against last week's. History: `git log`, tickets.

It is the only place the project commits to *what a plane is supposed to do*: skiff
L/D target (`res/ships/README.md:24`, "**8.1, measured off the log** … Target >= 10 either
way; the lever left is the hull bill -- #558, and #1237 …"), cruise/AoA/sink/static margin
rows, and a six-step "recipe for a new airframe" (`:139-…`) ending in "Then measure and
pin: L/D, cruise speed, static margin, stall margin."

### 1.7 The working conventions that bound any aero programme (QWEN.md + the work order)

These are not style notes; each one changes what an aero programme can cost.

- **Every close must name why** — `QWEN.md:6`: "close IDX --fixed <sha|#issue> |
  --superseded #issue | --dropped [why] | --not-a-bug <why>' (a close has to name why)". This
  is why §3 exists at all: the refusals are recorded in the tracker, not in memory.
- **Speculative tickets are welcome** — `QWEN.md:7-8`: "Create issues if anything looks odd,
  buggy or poorly designed. Issues can be speculative/future investigative work", with
  "'ELI5' level" titles and a body carrying repro / expected / impact on player / fix ideas.
  That is the licence behind #1099 (a groundwork ticket explicitly "not next-work") and #1353
  (a "Tracking thread. Comments requested.").
- **Performance is a stated constraint, not an aspiration** — `QWEN.md:9`: "Performance is
  very important as we might scale up the game a lot later", echoed at `DESIGN.md:25` ("Good
  perf & no allocations in hot paths"). The roadmap turned it into its own stage and then
  told people not to wait for it (`atmosphere_flight_roadmap.txt:866-870`).
- **The e2e budget is deliberately small** — `QWEN.md:14`: "Keep e2e use low - usually run
  1-5 cases (not selectors) per feature/ticket. If you find yourself running the same cases a
  third time, choose a different debugging strat. Don't e2e for changes you *know* will
  pass." `e2e/README.md:24-28` adds that the full battery "is slow … it belongs to
  `make release` and not to a working loop. Nothing caps or paces a run -- how much e2e a
  change deserves is the caller's judgement, not the runner's policy." This is the real
  friction for any aero law change: a re-baseline of ~189 flight cases is not free, which is
  exactly why the work order treats goldens as a cost ("`At most one new e2e case per
  feature`, and none for a change I know passes" — `reports/wind-everywhere2026_11_12/wind-everywhere.md:309`).
- **"There's a flag that dumps it"** is the default debugging move — `QWEN.md:22`: "If unsure
  if something is working, first thing to do is add some debug prints and run the game", plus
  `QWEN.md:23-25` for `--sim-press`, `--sim-mouse` and `--ui-click` ("prefer --ui-click
  AT_MS,\"Window/Label\" over --sim-mouse pixels: it clicks through imgui's own hit-testing,
  so a renamed/moved/hidden button fails the test instead of clicking empty space"). The aero
  programme's whole instrument set follows from this: `--drag-log`, `--slew-log`,
  `--atlas-dump`, `--solar-log`, `OSPAEROSYS=1`, `OSP_SHIP_DUMP=1`, and the two scripted
  measurement tools `e2e/aoa_polar.py` / `e2e/aero_quant.py`.
- **Adversarial review after every landed piece** — `QWEN.md:11-12`: "spawn a subagent to do a
  full adversarial quality pass … Always run subagents and commands in the foreground / wait
  for them to finish." The work order narrowed it on experience
  (`reports/wind-everywhere2026_11_12/wind-everywhere.md:304-308`): "**One adversarial pass
  per feature, at the end, never over its own fixes.** … The waste was recursing, not
  reviewing."
- **Generated files are load-bearing** — `Makefile:758-762`: parts.json "is STRICT … every
  number in that file comes out of gen_parts.py, so a hand edit there has no legitimate story
  -- it means a generated anchor (the #635 supersonic anchors, #1208's broadside fix, #1203's
  pod allowance) was quietly overwritten and **the flight model is the thing that ends up
  looking wrong**"; and `Makefile:886-894` runs `utils/check_atmo_band.py` on every
  `make test`, because "a top sets shellEdge … so it moves the rot frame, the
  LowOrbit/HighOrbit cuts, every spawn bed and the atlas disk".
- **Simplify, break freely, assert invariants** — `QWEN.md:3-5`: "don't worry about breaking
  changes if it improves the game … Look for opportunities to simplify. Use assert for
  important invariants". Plus the two memory rules that shape how this very file should be
  read: `QWEN.md:16` ("Don't use memory: the projects moves quickly and it's usually faster to
  re-derive") and `QWEN.md:27` ("Written reports … are immutable snapshots … Avoid reading
  and never edit after work is started").
- **A stronger version of the last one, from the aero line itself** —
  `reports/wind-everywhere2026_11_12/wind-everywhere.md:314`: "**Prefer invariants to
  goldens. A golden is a number with a hostage.**"

---

## 2. The staged plans that already exist on paper

### 2.1 `tmp/aero/atmosphere_flight_roadmap.txt` (2026-11-05) — Stage 0…7, 50 items

Self-described (`:1-9`) as "STAGED ENHANCEMENT ROADMAP … Snapshot: 2026-11-05 … Ticket
numbers are cross-references … an item does not depend on its ticket still being open.
Where an item is unticketed it says so." Sizes are `[S] [M] [L] [XL]` engineering effort
(`:15-29`). The index is `:92-107`.

State of every item, cross-checked against the tracker on 2026-12-02:

| item | size | ticket(s) the roadmap named | state today |
|---|---|---|---|
| **Stage 0 — Trust the numbers** (`:109`) | | | |
| 0.1 one honest stability readout (`:126`) | L | #514 #513 #507 #501 #500 | **partial** — #514 closed; #513, #507, #501, #500 all still open. Newer siblings: #1106 closed, #1108 open, #1138 open. |
| 0.2 deterministic aero bench (`:144`) | M | *"(unticketed; tests/ and --drag-log are the base)"* | **DONE** — filed as #655, closed 2026-11-17; shipped as `tests/test_aerosweep`, described in `Makefile:593-596` ("THE AERO BENCH (#655): one authored hull flown over a grid of alpha / beta / Mach, printing AND pinning the whole-surface law's answers"). |
| 0.3 exact rails crossing of air/ground (`:157`) | M | #340 | **not done** — #340 open ("At high warp a rails tick can step clean over the atmosphere and the ground"). Related: #1270 open, #1269 closed. |
| 0.4 terrain collision not camera-dependent (`:171`) | L | #488 | **not done** — #488 open. |
| 0.5 stop showing stale air on rails (`:185`) | S | #627 #449 #628 | **not done** — all three open. |
| 0.6 surface prograde + air-relative hold (`:196`) | M | #498 | **DONE** — #498 closed 2026-11-27 (`fixed by 9d658565`). The residue grew its own tickets instead: #1240 and #1242 **still open**, #1235 closed `fixed by f8d51aa7`, #1288 closed **superseded by #1325**. |
| **Stage 1 — Air that behaves like air** (`:212`) | | | |
| 1.1 decide + author credible atmospheres (`:226`) | L | #625 | **DONE** — #625 closed; work_order `:62` records rung A landed ("Ten of the eleven exponentials are authored layer tables now; Titan is the one left, on purpose"). |
| 1.2 day/night + latitude (`:256`) | M | *(unticketed)* | **landed anyway**, and by a different route — #687 closed, #724 open, #829 closed (phase lag). The roadmap's "smooth multiplier" is now `groundtemp.h` + `air_follow`. |
| 1.3 a wind field (`:271`) | L | *(unticketed)* | **DONE** — #688 closed; see `reports/wind-everywhere2026_11_12`, plus #775 (Rhines belts) in the review §2.4. |
| 1.4 gusts/turbulence (`:286`) | M | *(unticketed)* | **never filed** — `tea.py ls --keyword gust` returns one hit, closed #552, which is not a gust ticket; `reports/aerodynamics-roadmap2026_12_02/findings/02-tracker-inventory.md` §3.9 confirms zero. |
| 1.5 simple weather cells (`:298`) | L | *(unticketed)* | **disclaimed** — see §5 below. |
| 1.6 air-data readouts (`:310`) | S | *(unticketed)* | **partial, scattered** — #717 closed (wind row), #1091 open (ground track). No one ticket owns it. (#796, "the air under a hull is looked up several times per tick at the same place", is a caching/perf ticket, not a readout one.) |
| **Stage 2 — Wings that reward design** (`:325`) | | | |
| 2.1 one surface, one law (`:339`) | L | #551 | **not done** — #551 open since 2026-11-01. |
| 2.2 finite-wing lift slope (`:360`) | M | #555 | **not done** — #555 open. |
| 2.3 Mach-dependent CL_max/stall (`:375`) | M | #633 | **not done** — #633 open. |
| 2.4 body drag that changes with Mach (`:390`) | M | #635 | **largely landed, still open** — the anchors shipped on 2026-11-26: `dfe7c775` (the join seam), `2926de54` (hash + pins), `a895331d` ("The hull pays for the speed it is making; a fuselage's nose most of all (#635)", skiff_trim Cd 0.379 → 0.484 at Mach 4.4), `a326e3a6`, `ca3be061`. **62 of 85** parts in `res/data/parts.json` author `drag_forward_sup/_side_sup/_backward_sup`, generated from the Newtonian face integral over each shipped mesh; live today through `drag.h:475-476` (the 0.75/1.25 band), `drag.h:486 regimeMix`, `SilhouetteMemo::cdNumSup` and `vehicle.cpp:5035 mixAnchor`. `work_order.txt:40` — "The blunt body's cd reads no Mach -- decided exception (#635)." — was written 2026-11-09 and is **itself stale**: do not read it as the current law. What is genuinely unresolved is #1210 (the join is a ramp where a real blunt body steps) and the fact that `body_lift` has no Mach band at all. |
| 2.5 distribute hull drag where it is (`:406`) | L | #491 | **partial** — #491 still open, but the substrate arrived from other directions: #945, #947, #1090 all closed (per-part visible area, crossflow normal force, per-part credit readout). |
| 2.6 monotone post-stall + one damping owner (`:421`) | M | #487 | **not done** — #487 open; #585 (the phugoid symptom) open. |
| 2.7 yaw stability + side-slip damping (`:437`) | M | #482 #501 | **not done** — both open. |
| 2.8 wing grouping + signed induced drag (`:452`) | M | #565 #562 | **partial** — #565, #562 open; #556 and #570 closed (system merging rules landed). |
| 2.9 body lift for capsules/cylinders (`:467`) | L | *(unticketed)* | **DONE, opt-in** — became #1097 (filed 2026-11-22, closed same day, `--fixed d31d98a6`). See §4. |
| 2.10 ground effect (`:480`) | M | *(unticketed)* | **never filed** — keyword search finds nothing; review §6 `:525` says "untracked". |
| 2.11 flaps/slats/spoilers/airbrakes (`:493`) | L | *(unticketed)* | **never filed** (camber has no home; 02-tracker-inventory §3.6). |
| 2.12 downwash/wake/interference (`:506`) | XL | *(unticketed; research)* | **deferred on purpose** (`:956`). |
| **Stage 3 — Engines with envelopes** (`:523`) | | | |
| 3.1 one attitude allocator (`:535`) | L | #425 | **mostly landed** — `wo_roadmap_section.txt:31-36` corrects the roadmap: "3.1 '#425 one attitude allocator [L]' is MOSTLY LANDED … What #425 still owes is ROWS: RCS (#595) and wheel momentum (#579)." #425 open. |
| 3.2 RCS attitude (`:551`) | M | #595 | **DONE** — #595 closed. |
| 3.3 wheel momentum/saturation (`:565`) | M | #579 | **not done** — #579 open. |
| 3.4 ambient-pressure thrust/Isp (`:579`) | M | *(unticketed)* | **never filed**. |
| 3.5 throttle/ignition dynamics (`:592`) | M | *(unticketed)* | **never filed**. |
| 3.6 jet envelope (`:604`) | L | *(unticketed)* | **partly arrived sideways** — #1206 (open) added the energy cap; #1233 closed, #1234/#1207 open. |
| 3.7 solid motors (`:617`) | L | *(unticketed)* | **never filed**. |
| 3.8 boil-off/slosh (`:629`) | XL | *(unticketed)* | **deferred on purpose** (`:957-958`). |
| **Stage 4 — The air can hurt you** (`:646`) | | | |
| 4.1 reentry heat + plasma (`:659`) | L | #553 | **not done** — #553 open; groundwork ticket #1099 open and explicitly parked. |
| 4.2 max Q + structural limits (`:677`) | M | #554 | **not done** — #554 open. |
| 4.3 crash/impact damage (`:691`) | L | *(unticketed)* | **never filed**; DESIGN.md keeps it as a future-work question (`:38`). |
| 4.4 thermal soak/ablation (`:703`) | XL | *(unticketed)* | **never filed** (work_order `:101` keeps #728 as the parked design question). |
| 4.5 aeroelasticity/flutter (`:714`) | XL | *(unticketed; research)* | **deferred on purpose** (`:955`). |
| **Stage 5 — Ground and water** (`:731`) | | | |
| 5.1 water/buoyancy/splashdown (`:743`) | L | *"(unticketed; #618 closed the 'thick air underwater' bug)"* | **refused** — #618 closed as designed; work_order `:113`: "#618 flat rho0 below the datum and no water: no buoyancy, no splashdown, no water drag in src/." |
| 5.2 landing gear, wheels, suspension, brakes (`:755`) | XL | *(unticketed)* | **DONE** — DESIGN.md `:12`, `src/wheel.h`, e2e flight/850..853; planned in `reports/runway-wheels2026_11_14/runway-wheels.md` (Stages 0-4). |
| 5.3 surface materials/friction (`:767`) | M | *(unticketed)* | **never filed**. |
| 5.4 authored launch sites + runways (`:778`) | M | *(unticketed)* | **DONE** — #1275 (5 airstrips + 3 pads on Kerbin, `d3407cac`); its Earth half landed separately in `74466824` (twenty airfields), so this is not Kerbin-only. |
| **Stage 6 — Orbits and environment** (`:793`) | 6.1 J2 / 6.2 third body / 6.3 SRP-on-rails / 6.4 adaptive atmospheric warp | all *(unticketed)* | **all never filed** (keyword `oblateness` returns nothing). 6.1/6.2 also half-disclaimed at `:945-947`. |
| **Stage 7 — Scale and performance** (`:860`) | | | |
| 7.1 faster silhouette union (`:878`) | M | #474 | **not done** — #474 open. |
| 7.2 cache accuracy at the union jumps (`:890`) | M | #473 | **not done** — #473 open; see §5 item 3 for its own "do not". |
| 7.3 per-substep allocation (`:903`) | S | #645 | **DONE** — #645 closed. |
| 7.4 batch/parallel aero (`:913`) | L | *(unticketed)* | **never filed**. |
| 7.5 aero LOD (`:923`) | L | *(unticketed)* | **never filed**. |

Score: the roadmap has **50 items** (its own index, `:95-102`: 6+6+12+8+5+4+4+5 — the
"~40" here is `wo_roadmap_section.txt:5`'s own slip, now corrected). By the rows above:
**10 landed** (0.2, 0.6, 1.1, 1.2, 1.3, 2.9, 3.2, 5.2, 5.4, 7.3), **2 half-landed** (3.1,
3.6), **4 partial** (0.1, 1.6, 2.5, 2.8), **5 refused/deferred/disclaimed** (1.5, 2.12, 3.8,
4.5, 5.1), **15 never filed**, **1 landed-but-contested** (2.4) and **13 ticketed-but-undone**
(0.3, 0.4, 0.5, 2.1, 2.2, 2.3, 2.6, 2.7, 3.3, 4.1, 4.2, 7.1, 7.2) — a bucket the first pass
omitted. The roadmap's hole list at `:86-89` — "no body lift, no
Reynolds or viscosity effects, no Mach-dependent body Cd, no Mach-dependent CL_max, no
structural loads, no reentry heat, no wind, no water physics, and no landing gear" — is now
**false on three counts** (body lift #1097, wind #688, landing gear) and a standing decision
on one (Mach-independent blunt cd).

### 2.2 The work order's own numbering — `P#`, then `A0-A6`, then "POSITION not order"

Three generations live in the same file lineage:

- **#551's comment (2026-11-01) is the `P#` reference the task asks about**: "Sequencing
  note: this is **P2 of `tmp/aero/work_order.txt`** — after #455's drag-bill fix, before
  #425/#426. #506 (deflected plate adds no shape), #507 (margin ignores induced bills),
  #508 (surface past the flow still pushes) and #482's root cause all resolve inside this
  law change." **That P-numbering no longer exists in any surviving edition** (`tmp/` is
  gitignored, `.gitignore:37`; the earliest surviving edition,
  `tmp/aero/work_order_2026_11_02_am.txt`, uses a plain "NEXT (in order)" list). So the
  claim "#551 is P2" is now unverifiable except from the comment itself — and #551 is still
  open 31 days later.
- **Ladder A0-A6 (the air)** — `tmp/aero/work_order_2026_11_07_am.txt:171-201`. A0 (#412
  datum fixture) … A5 (#543 "the sound bar": Mach slope + wave cd, "Three regimes in one
  continuous function each, kinked in derivative only, both edges pinned from either side")
  are all `[x]`; **A6 is the payoff line, still `[ ]`**: "WHAT IT UNLOCKS: #553 reentry
  heat; #554 max Q and structural limits (q is already per-surface); jets past a single
  rho/rho_sea gate; wind and gusts (one home: airRelativeVel); #611/#615 -- the launch
  envelope and a profile-shaped delta-v cost … That is why the envelope waits." Wind has
  since shipped; the rest of A6 is still open.
- **The current edition refuses ordering** — `tmp/aero/work_order.txt:1-11`: "AERO WORK
  ORDER -- short edition, 2026_11_09 am (edit in place; keep it ~150 lines, ONE LINE PER
  ITEM) … This file is the law, the order, the index … [ ] todo [~] partial [-]
  deferred/decided-against. **POSITION not order**: reports/atmo_roadmap2026_11_07/atmo_roadmap.md."

### 2.3 The 2026-11-07 atmosphere ladder (rungs 1-15) and the temperature ladder A-F

`reports/atmo_roadmap2026_11_07/atmo_roadmap.md:324-347` numbers the *atmosphere* programme
1-15 and marks the current rung:

> 10. a surface with a temperature — **absent, prerequisite for everything below**
> 11. horizontal structure: latitude, altitude-of-terrain, local time — absent
> 12. wind: an air velocity field — absent (and un-ticketed)
> …
> The honest headline: **we are one full rung from being defensible on the worlds that exist,
> and we are not defensible on Kerbin, which is the world people will actually judge us by.**

Every one of rungs 6-12 has since been cleared (#685/#683/#686/#682/#625/#687/#688 all
closed). The successor ladder is `tmp/aero/work_order.txt:61-69`, "THE NEXT RUNG -- A
TEMPERATURE FIELD (ladder agreed 2026_11_09; B landed first, A is the gate on C-F)":
A `[x]`, B `[x]`, C/D `[~]`, D/E/F `[ ]`, and the tail is disclaimed (`:69`): "[-] Climate,
humidity, rain, clouds-as-physics: disclaimed in the roadmap, out loud, forever."

### 2.4 Feature-stage plans (the house style): parachutes, runway-wheels

Both are written as numbered stages with an explicit **Exit** per stage and an explicit
out-of-scope list.

- `reports/parachutes2026_09_26/parachutes.md:243-302` — Stage 1 "part type + deploy state
  (no physics yet)", Stage 2 "the drag term + deploy control", Stage 3 "feel & data"
  (drogue+main, chute burst), Stage 4 "touchdown integration (depends on `part-damage`)".
  Stages 1-3 shipped. **Stage 4 is unbuilt because the failure mechanic does not exist** —
  the same wall as roadmap 4.3 and work_order `:57`.
- `reports/runway-wheels2026_11_14/runway-wheels.md:3-14` (the quote splices line 3 and lines 13-14):
  > Status: **PLAN — no game code written.** … Everything else (rovers, retracting gear,
  > wheel spin animation) is explicitly out of scope, with hooks noted where DESIGN.md asks
  > for them later.

  All five stages shipped (`### Stage 0`…`Stage 4` at `:195, :229, :255, :321, :345`). Its §6 (`:356-377`) is the model for how an aero feature should
  declare its relationship to DESIGN.md's future work — e.g. "**Ground vehicles (wheels,
  suspension, brakes):** this plan *is* their foundation … The one missing channel is
  **drive** … Deliberately not built now." DESIGN.md `:34` now carries that conclusion
  verbatim.

### 2.5 The newest plan: `reports/atmo-flight-review2026_11_27/README.md` §7 (P0-P3)

`reports/atmo-flight-review2026_11_27/README.md:537-572`, "## 7. Sketched next steps (my
suggested order)":

> **P0 — guard what exists.**
> 1. Run `make test` + a flight-case subset in CI (#1205). Everything below is
>    safer once the 189 flight cases gate pushes.
> 2. Cap the aero impulse (#716) — one clamp, removes the dense-air fling class.
> 3. Fix the player-facing flight bugs: #1136 (runway flip), #1192 (10× brake),
>    #950 (unflyable shipped ships), and the readout trio #1221/#1222/#1225.
>
> **P1 — make planes and spaceplanes a real vehicle class.**
> 4. Close the jet family: intake drag (#1207), fan energy (#1233), exhaust-scale
>    leak (#1234), then *ship* a high-speed engine/scramjet part (#1206) with a
>    thermal-choke ceiling so it isn't a free ride.
> 5. Transonic honesty: stall collapse (#633) and the blunt-body band shape
>    (#1210) — these two decide whether fast flight *feels* like the sound bar.
> 6. Aspect-ratio lift slope (#555) — small formula change … big correctness win for stubby
>    wings; the lifting-system machinery already computes AR.
>
> **P2 — consequences.**
> 7. Heating groundwork (#1099 → #553/#728) … 8. Structural limits / max-Q (#554) …
> 9. Soft air top (#816/#929) — a taper over the last scale height, which also
>    softens the rails handoff (#340).
>
> **P3 — scale and polish.** 10. … (#474/#958/#1139/#1110) before part counts grow.
> 11. Ground effect (untracked — file it), gusts when weather lands, more vehicle types …
>
> Sequencing note: P1.4 before P2.7 is deliberate — a scramjet without a thermal
> ceiling is exactly the "free ride" #1206 refused to ship …

Since it was written (5 days ago): P0.3's readout trio is **done** (#1221, #1222, #1225
closed), #1192 is **closed**, #1233 is **closed**; P0.1 (#1205) and P0.2 (#716) are **still
open**, and #950 is **still open**. Note P2.9 contradicts a parked decision — see §5 item 2.

Its overall verdict (`:22-46`), worth quoting because it sets what the project thinks is
already finished:

> **The atmosphere side is in very good shape — better than most space games.** …
> **The flight model is ambitious and mostly sound, but it is a "good textbook"
> model, not yet a complete one.** …
> **The biggest gameplay gap is air-breathing propulsion.** …
> **The biggest process gap is CI.** The push workflow runs lint and generated
> checks only — neither `make test` nor the 566 e2e cases run on push (#1205).
> A red flight case sat on master for two days recently. For a subsystem this
> numerical, that is the first thing I would fix.

---

## 3. Prior recommendations that were NOT followed, and what the record says why

1. **Roadmap 2.4 (`:390`) asked for Mach-dependent body drag. The project recorded a
   decision *against* it in 2026-11-09 and then shipped it on 2026-11-26.** The recorded
   decision, `tmp/aero/wo_roadmap_section.txt:44`: "2.4 (#635) reads as a hole in the
   roadmap; THE LAW above records it as a DECISION (a blunt body reads no Mach, on purpose).
   It is an open choice that needs authored anchors, not a defect." The authored anchors
   landed seven weeks later (`a895331d` and four siblings; see §2.1 row 2.4), so this entry
   is a *reversed* decision, not a standing one — and the on-file text in `work_order.txt:40`
   is stale. What survives of the argument is `#1099`'s second comment putting numbers on the
   cost of getting the regime wrong: "a blend that stays pinned at its subsonic anchors all
   the way to Mach 7", with `capsule_r0.5h1.5` nose-on Newtonian 0.234 vs authored 0.35
   (1.5× **over**) and base-on 2.000 vs 1.3 (1.5× **under**); and #1210 (open), which
   attacks the join's *shape* — a step, not a ramp — rather than the decision.
2. **A coefficient retune was applied and reverted because it was the wrong lever.**
   `reports/hull-drag2026_11_17/hull-drag.md:316-336`, "Why #936 (the coefficient retune)
   was reverted" (in the report's words; the retune never got a commit — `git log
   --grep=936` finds no aero commit and therefore no revert, and the draft survives in
   `tmp/keep936/`, timestamped 2026-11-17). The report says: "It is the wrong lever … The tank/engine half is exactly inert once #945
   lands … Layer #936 on top of #945 and the mean drops 0.438 → 0.366 (CdA 28.9 m²): two
   corrections for one error." #936 is **still open** as a question, and #945 closed instead.
   `res/ships/README.md:126` states the same principle for authoring: "This is NOT a reason
   to author a lower Cd: the stack is what a player builds, so the number it pays is the
   honest baseline."
3. **The review's P2.9 "soft air top" runs straight into #929's refusal.** #929 is open and
   titled "…parked as a fudge"; its body: "It was considered on 2026-11-16 and
   **deliberately shelved** — a taper is a made-up gradient plastered over the last
   kilometre of a column the layer table otherwise describes honestly". It also forbids the
   cheaper alternative: "**So the fix is not a taller shell.** … #682's 'a top at 10 scale
   heights is a distance rule, not a thinness rule' must not be answered by extending tops."
   The 11-27 review repeats the recommendation anyway (`:560-562`) without citing #929's
   refusal. **Unresolved.**
4. **Roadmap Slice A front-loads 0.1; the ladder overrode it.**
   `tmp/aero/wo_roadmap_section.txt:48-51`: "Its Slice A front-loads 0.1 (five readout
   tickets, L). Same FAMILY as the ladder's #644/#649 … but the ladder's are ticketed,
   smaller and already in flight. Keep the ladder, then 0.1, then #655." The order that
   actually ran was: ladder → #655 (the bench, 0.2) → and **0.1 is still unfinished**.
5. **The roadmap's own sizing was corrected by the work order.**
   `tmp/aero/wo_roadmap_section.txt:31-36`: "3.1 '#425 one attitude allocator [L]' is
   MOSTLY LANDED … which contradicts its [L]." And "`0.6 (#498) is half landed … That is the
   whole of #498 now, and it is small." A new programme should not trust the roadmap's
   `[L]/[M]` tags without re-deriving them.
6. **A big law change was gated behind an authoring pass that never happened.**
   `tmp/aero/wo_roadmap_section.txt:52-55`: "Do not let 2.1 (#551, one surface one law) land
   quietly: it reopens #494's deflection-only law, which THE LAW above records as a decision,
   and it re-tunes every shipped fin, tail and #492 trim. It is the right cure for #482's
   100-degree rudder, but it is a data pass as much as a code pass." #551 remains open, and
   `tmp/aero/work_order.txt:42` still states the old law as live: "Control surfaces:
   DEFLECTION ONLY, and they pay. No alpha term and no surface pitching moment => ALPHA = 0
   is the ONLY pitch equilibrium for symmetric parts".
7. **Two airframes were deleted rather than maintained** — `res/ships/README.md:135-137`:
   "The jet and the glider were deleted (2026-11-01): they were rockets with wings bolted
   on, and their envelope cases cost more to keep than they were worth. A new airframe
   should be built from this recipe and get its own row here." Same for the `fuselage_r*`
   spindle (#1211, `res/ships/README.md:126-134`). Envelope coverage is deliberately cheap.
8. **The 11-27 review's P0.1 (CI runs `make test` + flight cases) has not happened in five
   days** — #1205 open. The corroborating record predates it: `reports/hull-drag2026_11_17/hull-drag.md:371-375`
   ("`make test` does not run e2e … CI is not lint-only, but close … Nothing in the normal
   loop executes the battery") and `reports/aerodynamics-roadmap2026_12_02/findings/02-tracker-inventory.md`
   already notes #1239 ("A 947 case band is red on master…").

---

## 4. Lift coverage: what the prior documents say about which parts lift

**The prior plan explicitly said hulls do not lift, and explicitly parked body lift as
unticketed.** `tmp/aero/atmosphere_flight_roadmap.txt:86-89`:

> Known holes that matter for the roadmap: **no body lift**, no Reynolds or viscosity
> effects, no Mach-dependent body Cd, no Mach-dependent CL_max, no structural loads, no
> reentry heat, no wind, no water physics, and no landing gear.

`tmp/aero/atmosphere_flight_roadmap.txt:467-479` — **2.9 [L] Body lift for capsules and
cylinders, "Ticket: (unticketed)"** — is the whole item, and it puts body lift in **Slice C**
(`:991`), i.e. third, not first. It wanted: "give non-lifting hulls a lift coefficient at
angle of attack, with a centre of pressure and a stall … A capsule at AoA should generate
some lift; a cylinder should be weakly lifting, not a pure drag body … Depends: 2.3, 2.4.
Risk: big balance change."

**That was overtaken by events.** #1097 ("The hull makes no lift at all, so shuttle- and
lifting-body-style craft can't glide like the real thing") was filed 2026-11-22 and closed
the same day, `resolution: fixed by d31d98a6`. Its shipped law (#1097's close comment,
2026-11-22T12:14:33Z):

> per body part, at its own local flow, `cda = drag_cd · bodyLiftCdA(cl, cosA, visible)` …
> force `â · (q · cda)`, `â = axisW − uhat·cosA` — magnitude `q · cl · visible · sin·cos`,
> perpendicular to the FLOW, leeward for cl>0, invariant to an inverted mount.

**The "Newtonian lift angle" that #1097 parked** — this is the text the task asks for. It is
in #1097's body, section "## Alternatives considered and rejected (unchanged)":

> - Bottom-view planform union as the area source: wrong partition semantics (from below, a
>   wing above the tank loses its strip to the tank, yet still lifts) and adds nothing the
>   flow-direction exposure doesn't already give a pressure law.
> - **Newtonian convex-face integral: honest at hypersonic, yields drag AND normal force
>   from one integral, but REPLACES the authored drag anchors and overpredicts slender
>   bodies. Keep in reserve for when the regime turns blunt-dominated (#1099 is that filing
>   cabinet).**
> - Unifying all lift onto the silhouette: no — circulation lift (wings) is planform ×
>   slope(a) physics, unrecoverable from any flow-direction projection (a level wing's
>   projected area is ~zero), and its induced/stall/Mach/trim machinery (#462/#543/#556) has
>   no silhouette analogue. Two laws, disjoint part sets.

The same three options appear in #1097's first comment (2026-11-22T08:04:39Z) with the
recommendation spelled out:

> **Two law candidates for the body side:**
> 1. Bolt-on: N = q x silhouette area x sin(a)cos(a), or an authored body_cl anchor, applied
>    at the bill's cp. Cheap and tunable; a fit, not physics.
> 2. Newtonian face integral: sum -2q (vhat.n)^2 n over hull convex faces with vhat.n < 0. …
> **Recommendation: bolt-on first (authored anchor, gated per def), keep the Newtonian
> integral in reserve for when reentry Mach makes the regime blunt-dominated.**

And a hard boundary that a lift-coverage programme must not cross (`#1097` comment,
2026-11-22T08:04:39Z; the body's third rejected bullet restates the same argument in
different words — "Unifying all lift onto the silhouette: no — circulation lift (wings) is
planform × slope(a) physics, unrecoverable from any flow-direction projection"):

> **Do NOT unify all lift onto the silhouette.** The union projects ALONG the flow: a level
> wing's projected area is ~zero, while its lift is slope x alpha x PLANFORM (circulation
> physics). Span/AR/induced (#462/#556), stall, Mach slope correction (#543), trim/deflection
> authority, rate damping (#487) are all unrecoverable from a 2-D union. Two laws stay:
> circulation lift (surfaces) + pressure/form force (bodies).

What coverage exists today, per the newest review (`reports/atmo-flight-review2026_11_27/README.md:267-272`):
"**Body lift** (#1097, opt-in `body_lift`) gives a wingless hull a Shuttle-style reentry
trim: `F ∝ q c_l A_vis sinαcosα`, perpendicular to the flow. Only one test-fixture part
ships it today (#1231 notes it is not a real catalogue part yet)."

So lift coverage stands as: **wings + control surfaces lift by circulation; hulls lift only
if a def authors `body_lift`, and exactly one fixture part does** (#1231 open: "The Lifting
Body part in the VAB palette is a test fixture, not a ship part"). The open edges the record
already names: #1108 (VAB `buildStability` cannot price hull lift), #1111 (body-lift arm on
a cache HIT untested in the vehicle), #1140 (nothing checks a hull part's lift/drag pair at
load — "a mod's part can glide 4.7:1 with no wing"), #1141 (a thick hull part's body lift
"beats a Newtonian plate below ~25 deg"), #1107 closed but its authoring half still owed,
and #1210's "the lifting body's lift has no band" (no Mach band on body lift).

The still-live *unlifted* cases from the older docs: no rotor/prop disc law, no ground
effect, no camber/flap lift, no dihedral/β effect — each evidenced as an absence in
`reports/aerodynamics-roadmap2026_12_02/findings/02-tracker-inventory.md` §3.1, 3.3, 3.4,
3.5, 3.6.

---

## 5. Explicit "do not do X" instructions a new programme must respect

1. **#1099 — "Do NOT build yet"** (open, Priority/Low, Size/L), verbatim body heading:
   > ## Do NOT build yet
   > No heating/stress regime exists yet, and the blend needs tuning data we'd only gather
   > once something reenters for real. Groundwork ticket, not next-work.

   Its *reason for existing* is also stated and should not be re-litigated: "Not because the
   lift angle (parked as a rejected alternative in #1097 — read that body first), but because
   **per-face pressure is the natural substrate for reentry heating, stress, and part
   failure**."
2. **#929 — the taper is parked as a fudge, and the top stays put** (see §3 item 3). Its own
   "What would make it worth spending" list is the only licence to revive it: a feature that
   needs a continuous force at the shell edge (aero-braking, chutes near the top, jet
   flame-out, reentry interfaces), #716 biting on a crossing, or a straddling e2e bed going
   flaky. And its pin rule: "If it is ever done, pin the property not the value … bound the
   per-tick change in aero force for a hull crossing the top, and keep the exact zero above it."
3. **#473 — the rim is not the bug.** (open, Kind/Bug, Priority/Medium): "Rebuilding the
   probe with 37 nodes over +-90 gives the same 5 deg cells and the same 8.3%, **so this is
   NOT a rim problem and refining the rim will not fix it**." Plus the shipped guard: "Stage 1
   refuses the region: past +-75 the caller answers with the exact union, which costs time and
   never error." A programme that "improves the cache resolution" without targeting the kink
   is pre-committed to a null result.
4. **User decisions, do not touch unprompted** — `tmp/aero/work_order.txt:13-16`:
   > #679 a stopped ring-steered ship keeps firing RCS -- the user is still thinking. Ask
   > before #664 (a test PCH), #645's Scratch job, any ladder conversion, or whether an e2e
   > case should FAIL when its run trips the #402 sim-time warning. … no VAB gating for new
   > airplane parts.
   >
   > SHIPPED, do not re-open: Kerbin is Earth-like -- 288.15 K dry air, rho0 1.225, seven
   > US76 levels, top 85 km (#686/#690). Shay and Laythe ride that answer (#700).
5. **Decided, so nobody re-files it** — `tmp/aero/work_order.txt:112-115`: "#618 flat rho0
   below the datum and no water: no buoyancy, no splashdown, no water drag in src/. #623 the
   ceiling reads are ROCKET thrusters and an RCS-only hull reads 0.0. #594 no hull-owned
   authority cache (bad trade ~5.7 ms/30 s…). #656 the flight windows build rows twice a
   frame ON PURPOSE." Plus the law line "The blunt body's cd reads no Mach -- decided
   exception (#635)" (`:40`).
6. **Deliberately deferred / probably not worth it** — `tmp/aero/atmosphere_flight_roadmap.txt:939-962`,
   prefaced: "These are not missing by accident. They are either low gameplay return for the
   complexity or would fight the game's chosen abstractions." The list bans: full N-body as
   default, gas stratification/humidity/biosphere chemistry, full climate/season sim, "Full
   CFD, Reynolds-averaged turbulence or a real compressor map. The game needs plausible
   forces and readable envelopes, not wind-tunnel accuracy", aeroelasticity, downwash/wake,
   boil-off/ullage/slosh, per-surface density gradients, and "**Thermal destruction as a
   default. Heat should be a design problem first; destruction is a difficulty option.**"
7. **Climate, disclaimed forever** — `reports/atmo_roadmap2026_11_07/atmo_roadmap.md:391-397`
   and `tmp/aero/work_order.txt:69`. DESIGN.md `:59` keeps climate/weather in *Speculative*.
8. **Do not convert an authored H in a drive-by** — `tmp/aero/work_order_2026_11_07_am.txt:180-181`:
   "#625 (several authored H are guesses -- do NOT re-author one in a drive-by; it moves
   drag/q/jet gate/top()/bands/goldens)." The band gate makes this mechanical:
   `Makefile:893-894` runs `utils/check_atmo_band.py` on every `make test`, and
   `Makefile:886-890` explains that a top moves shellEdge, the LowOrbit/HighOrbit cuts,
   every spawn bed and the atlas disk.
9. **Do not enshrine a symptom as a golden** — `tmp/aero/work_order_2026_11_07_am.txt:168-169`
   ("Do not enshrine the dive as a golden"); `tmp/aero/work_order.txt:58` "NO hidden red bar".
10. **Rejected ideas (whole game)** — DESIGN.md `:73-78`: money, weapons, flags/real-world
    organisations, multiplayer, user telemetry. And DESIGN.md `:29`: "Buildings in space …
    static orbiting buildings on rails, not dynamic vehicles."

---

## 6. Tensions between the prior plan and the current backlog

1. **Two incompatible priority systems, five weeks apart.** The 11-05 roadmap's front slice
   is *measurement* (0.1, 0.2, 0.3, 0.6 then 2.1/2.6/2.7 — `:970-977`); the 11-27 review's
   P0 is *CI + an impulse cap + player-facing runway bugs* (`:539-545`). Neither is
   reconciled, and #551 (roadmap Slice A's fifth item) has sat open since 2026-11-01 while
   the backlog's newest aero work is the runway family (#1290, #1293, #1261, #1258, #1136,
   #1328 — mostly `Topic/Vehicle`, not `Topic/Aero`).
2. **The backlog is dominated by ground roll; both plans treat ground work as finished.**
   `DESIGN.md:12` lists the runway as *current state*; the 11-05 roadmap's Stage 5 is
   satisfied; the 11-27 review puts the runway bugs in P0.3. Yet 148 open `Topic/Vehicle`
   issues and the five newest Critical/High flight bugs (#1254 closed, #1290, #1262, #1261,
   #1258 open) are all about the deck, not the air. Meanwhile the one law that would explain
   near-deck behaviour — ground effect, roadmap 2.10 (`:480`) — has **never been filed**
   (review `:525` says "untracked"; 02-tracker-inventory §3.3 confirms).
3. **Jet/spaceplane ambition vs the roadmap's ordering.** The roadmap puts the atmosphere
   decision 1.1 *before* jet envelope work, and says doing Slice B **before the atmosphere
   decision** "would force two re-baselines" (`:999-1000`) — it is not a Slice B/Slice C
   ordering claim. The review's P1.4 *ships a scramjet part first* and puts the
   thermal ceiling as its own caveat (`:569-572`). #1206 is open and is the review's "biggest
   gameplay gap" (`:37`); the roadmap never gives jets a Stage-1-level priority at all.
4. **The soft top: review P2.9 vs #929's explicit refusal** — unresolved, see §3 item 3.
5. **The blunt-body Mach question was a three-way contradiction, and the middle leg moved
   under it.** `work_order.txt:40` recorded "the blunt body's cd reads no Mach" as a decided
   exception (2026-11-09); #635 shipped its anchors on 2026-11-26 and is still open; #1210 is
   open on the join's shape. A programme that "just fixes Mach drag" no longer collides with a
   no-Mach decision — it collides with #1099's "Do NOT build yet" for the reentry regime,
   with #1210's step-versus-ramp question, and with the pair-fitting rule that ties a hull's
   `body_lift` to its drag anchors.
6. **Body lift: the roadmap parked it third (Slice C), the tracker shipped it in a day —
   with the tuning debt still unpaid.** #1097 closed default-0 with one fixture part;
   #1231, #1140, #1141, #1108, #1111, #1107's authoring half are the consequences. The
   roadmap's own warning came true in miniature: "Risk: big balance change; needs an authored
   or derived body-lift model and a careful stall" (`:477-478`).
7. **Performance items are the least-followed part of the plan.** Stage 7 exists precisely
   because of QWEN.md `:9` ("Performance is very important as we might scale up the game a lot
   later") and the roadmap even says to pull it forward (`:866-870`: "Pull 7.1 and 7.2 forward
   as soon as 0.1 or 2.5 makes the cost visible; do not wait for a 'performance stage'").
   #474 and #473 are still open; #958 and #1139 were filed later and are open; only 7.3
   (#645) landed — and `tmp/aero/work_order.txt:43` warns "#645 must not undo that"
   (actuators.h taking authority rows as container templates).
8. **The test-instrument question the roadmap answered has spawned a second, unanswered one.**
   #655/0.2 landed as `test_aerosweep` (Makefile `:593-596`), and `e2e/aoa_polar.py` exists
   because "#1211 asked for this before anyone quotes a shaping win ('Cd wallows across AoA
   0.1..2.8 deg and any CdA delta under ~15% is noise')". Neither gates anything: #1205 open.
   The 11-27 review's reflection (`:612-614`) asks for a `--aero-sweep` **CLI** over the
   shipped catalogue — still unbuilt and unticketed.
9. **The tracker is now the plan, and the plan says that is a failure mode.**
   `tmp/aero/wo_roadmap_section.txt:22-29`: "ROADMAP LINES, DELIBERATELY NOT TICKETED (yet):
   1.2 day/night, 1.3 wind, … 2.9 body lift, 2.10 ground effect, 2.11 flaps … **25 open
   tickets describing a future game is how a tracker becomes wallpaper**, and most of them
   wait on decisions, not on code." Six of those lines have since been ticketed-and-shipped,
   three were disclaimed, and the rest remain unfiled — with 63 open aero tickets today.
10. **A question dated today, filed after every document above, implicitly reopens the
    design premise.** #1353 (2026-12-02, Kind/Documentation, Priority/High, Size/L,
    open): "In OSP players can place parts in arbitrary positions. What does this mean for
    our aerodynamics system? What's good, what's bad, what can be improved? Tracking thread.
    Comments requested." No document surveyed here answers that — the 11-05 roadmap's rule 2
    ("laws that fall out of geometry and physics over per-part fudges") is the closest
    existing position, and the silhouette-union machinery (#463/#945/#947/#1090) is the
    answer already paid for.

---

## 7. Unclaimed paper (what a new programme has to supply)

- No document on file states an aero **priority order that both the 11-05 and 11-27 authors
  agree on**; the only surviving order-claim is `tmp/aero/work_order.txt:7`'s "POSITION not
  order". Anything new has to say which numbering it replaces.
- Four things the prior plans name as *decision gates* rather than work, none of which has an
  answer on file: what Kerbin-class atmosphere a **jet route to orbit** requires (#1206 ×
  roadmap 1.1); whether heat is a *resource* or a *reading*, and which parts carry it
  (`tmp/aero/work_order.txt:101`, #728's five questions (a)-(e)); whether structural failure
  is a "core pillar" at all (roadmap `:955`); and now #1353's arbitrary-part-placement
  premise.
- Gaps with **no ticket and no disclaim** (i.e. genuinely unowned, not declined):
  ground effect (2.10), flaps/camber (2.11), gusts (1.4), ambient-pressure rockets (3.4),
  throttle dynamics (3.5), solid motors (3.7), crash damage (4.3), surface materials (5.3),
  J2 (6.1), third-body (6.2), SRP/rail-drag (6.3), adaptive atmospheric warp (6.4), batched
  aero (7.4), aero LOD (7.5), plus the 16 items in
  `reports/aerodynamics-roadmap2026_12_02/findings/02-tracker-inventory.md` §3.
- The one recommendation that has never been contradicted, and that both plans and the work
  order agree on: **fix the measurement before the fidelity.** It landed once (#655, the
  aero bench) and the review's own reflection asks for its second half (`README.md:612-614`:
  "A single `--aero-sweep` CLI exposing `test_aerosweep`'s grid to the shipped catalogue …
  would let reviews and players answer 'how does this ship fly at M 1.5' without building a
  harness").

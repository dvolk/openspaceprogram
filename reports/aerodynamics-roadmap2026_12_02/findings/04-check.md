# Check 04 — fact-check of `findings/04-prior-direction.md`

Read-only pass, 2026-12-02. Nothing in the checked document was edited. Sources re-read:
`tmp/aero/atmosphere_flight_roadmap.txt`, `tmp/aero/work_order.txt`,
`tmp/aero/work_order_2026_11_02_am.txt`, `tmp/aero/work_order_2026_11_07_am.txt`,
`tmp/aero/wo_roadmap_section.txt`, `reports/atmo_roadmap2026_11_07/atmo_roadmap.md`,
`reports/atmo-flight-review2026_11_27/README.md`,
`reports/hull-drag2026_11_17/hull-drag.md`, `reports/wind-everywhere2026_11_12/wind-everywhere.md`,
`reports/parachutes2026_09_26/parachutes.md`, `reports/runway-wheels2026_11_14/runway-wheels.md`,
`DESIGN.md`, `QWEN.md`, `Makefile`, `e2e/README.md`, `e2e/aoa_polar.py`,
`res/ships/README.md`, `res/data/parts.json`, `src/{drag.h,shipdef.h,vehicle.cpp}`,
the tracker (`utils/tea.py show/ls`, incl. `--comments`), and `git log`/`git show`.

Tolerance: ±3 lines, with drift reported anyway.

## Verdict summary

- **Every quoted fragment in the document was checked (the task's named set plus every other
  `file:line` and `#NNN` reference, and all 50 roadmap item headers).** All of them exist at
  the cited place — verbatim, or with an honest ellipsis — **except where the document's
  *gloss* changes what the quote means** rather than the quote itself.
  All quotes attributed to the roadmap, the work orders,
  `wo_roadmap_section.txt`, `atmo_roadmap.md`, the 11-27 review, the hull-drag report,
  `res/ships/README.md`, `DESIGN.md`, `QWEN.md`, the `Makefile`, `e2e/README.md`,
  `e2e/aoa_polar.py`, #1097, #1099, #929, #473 and #551 are real and mean what the
  document says — **with three exceptions where the document's gloss changes the meaning**
  (W1, W2, W12) and one wrong file attribution (W9).
- **WRONG (fix in place): 9** — see §WRONG below.
- **Drift within tolerance but worth correcting: 4.**
- **Unsupported / not evidenced by the source the document implies: 2** (the "#936 applied
  and reverted" phrasing against git, and #796 as air-data-readout evidence).
- **Tracker states: 60+ issue states re-checked, every one in the sampled table rows
  matches**, with two exceptions (§WRONG W2 status, W14 close-reason parenthetical).
  Header counts (498 open / 63 Topic/Aero / 22 Topic/Atmosphere / 148 Topic/Vehicle) ✓.

---

## A. Quote-by-quote (file:line)

### `tmp/aero/atmosphere_flight_roadmap.txt`

| doc claim | verdict | evidence |
|---|---|---|
| `:31-40` three rules ("Fix the measurement before the fidelity" / "Prefer laws that fall out of geometry and physics over per-part fudges" / "Every realism feature needs a playable default or a difficulty switch") | **CONFIRMED** | lines 31-40, verbatim incl. numbering and indentation |
| `:1011-1026` closing note + "The highest-leverage change is not a new force law. It is 0.1 plus 0.2: one honest stability readout and a bench that can prove it." | **CONFIRMED** | "CLOSING NOTE" 1011-1012; paragraph 1014-1019; the leverage sentence 1021-1022 |
| `:86-88` "no body lift, no Reynolds … and no landing gear" | **CONFIRMED** | lines 86-89 (quote runs to 89; drift +1) |
| `:1-9` self-description ("STAGED ENHANCEMENT ROADMAP … Snapshot: 2026-11-05 … an item does not depend on its ticket still being open. Where an item is unticketed it says so.") | **CONFIRMED** | 1-12 (drift +3 at the tail) |
| `:15-29` sizes `[S][M][L][XL]` | **CONFIRMED** | 15-26 |
| `:92-107` index | **CONFIRMED** | "AT A GLANCE" 92-106 |
| stage lines `:109, :212, :325, :523, :646, :731, :793, :860` | **CONFIRMED** | exact for all eight `STAGE n -- …` headings |
| every item line cited (`:126, :144, :157, :171, :185, :196, :226, :256, :271, :286, :298, :310, :339, :360, :375, :390, :406, :421, :437, :452, :467, :480, :493, :506, :535, :551, :565, :579, :592, :604, :617, :629, :659, :677, :691, :703, :714, :743, :755, :767, :778, :878, :890, :903, :913, :923`) and the sizes the table gives | **CONFIRMED** | all 46 hit exactly; sizes match (the doc lumps Stage 6's four items into one row, so their lines — 806, 818, 830, 843 — are not individually cited) |
| "ticket(s) the roadmap named" column (incl. `0.2 "(unticketed; tests/ and --drag-log are the base)"`, `0.5 #627 #449 #628`, `2.7 #482 #501`, `2.8 #565 #562`, `5.1 "(unticketed; #618 closed the "thick air underwater" bug)"`, `1.5 "(unticketed; probably after 1.3)"`) | **CONFIRMED** | all 50 `Ticket(s):` lines (127-924) match; source says "Tickets:" for 0.2, doc renders "Ticket:" — trivial |
| `:467-479` item 2.9 body ("give non-lifting hulls a lift coefficient … Depends: 2.3, 2.4. Risk: big balance change") | **CONFIRMED** | 467-478; the doc's §2.1 quote of the risk line ("…and a careful stall", `:479`) is 477-478 (drift -2) |
| `:939-962` "DELIBERATELY DEFERRED / PROBABLY NOT WORTH IT" + preface + "Full CFD, Reynolds-averaged turbulence …" + "Thermal destruction as a default. Heat should be a design problem first; destruction is a difficulty option." | **CONFIRMED** | 939-962; preface 942-943, CFD 952-954, thermal 961-962; the ban list the document enumerates is the list on 945-962 |
| `:945-947` (6.1/6.2 "half-disclaimed"), `:955` aeroelasticity/structural-failure pillar, `:956` downwash, `:957-958` boil-off | **CONFIRMED** | exact |
| `:970-977` Slice A order `0.1 0.2 0.3 0.6 2.1 2.6 2.7` | **CONFIRMED** | 970-977; so "#551 is Slice A's fifth item" ✓ (2.1 is fifth) |
| `:991` body lift in Slice C | **CONFIRMED** | 986-993 |
| `:999-1000` "would force two re-baselines" | **WRONG gloss (W1)** | see §WRONG |
| `:866-870` "Pull 7.1 and 7.2 forward as soon as 0.1 or 2.5 makes the cost visible; do not wait for a "performance stage"" | **CONFIRMED** | 867-869 |
| file is "1027 lines" | **WRONG (W10)** | 1026 lines (`wc -l`, trailing newline present); the 1027 figure is copied from `wo_roadmap_section.txt:5`, which is itself wrong |

### `reports/atmo_roadmap2026_11_07/atmo_roadmap.md`

| doc claim | verdict | evidence |
|---|---|---|
| filename (`atmo_roadmap.md` is the real name) | **CONFIRMED** | `reports/atmo_roadmap2026_11_07/atmo_roadmap.md` |
| `:26-28` "an expert should not say **"that's nonsense"**…" and "it is explicitly about the atmosphere, not the airframe" | **CONFIRMED** | 26-28 verbatim; the gloss is fair — the file's own frame is "if a planetary atmosphere scientist or a spaceflight engineer booted this game and read its instruments" (`:5-7`), title "Where the atmosphere is going" (`:1`) |
| `:32-41` three costs A/B/C | **CONFIRMED** | table 33-37, prose 39-41 |
| `:43-45` "A and B are nearly done and cheap to finish…" | **CONFIRMED** | 43-44 (drift -1) |
| `:46-49` "An expert forgives a simplification that is *named*…" | **CONFIRMED** | 46-48 (drift -1) |
| `:324-347` rungs 1-15 + the three rung quotes + "one full rung from being defensible… not defensible on Kerbin" | **CONFIRMED** | heading 324, rungs 326-341, headline 344-346; all three quoted lines verbatim (336, 337, 338) |
| `:391-397` climate disclaimed forever | **CONFIRMED** | 391-396 |
| "699 lines" | **WRONG (W10)** | 698 |

### `tmp/aero/work_order.txt` (short edition, 2026_11_09 am)

| doc claim | verdict | evidence |
|---|---|---|
| `:16` AUTHORING LICENCE block | **CONFIRMED** | line 16 verbatim (the "#735 albedo table, #722's discipline, #686's datum argument", "#738" tail included) |
| `:57-58` "THE GAME HAS NO FAILURE MECHANIC … (game.cpp:2215-2246) … HEAT FAIRNESS LAW … NO hidden red bar (84cb9542, 00db0834) — KSP's filling bar is the one design ruled out" | **CONFIRMED** | 57 and 58 verbatim; **nit**: the doc's blockquote silently drops the tail of line 57 ("Fair template in-house: EC / BuildPower (#644) … #652's silent mid-warp black-out is the cautionary opaque failure.") with no ellipsis, so two bullets read as one sentence |
| `:53` readout rule ("off a DIRECTION -> dash; summed off FORCES or solved from the BODY -> print"; "ABSENT means NO SOURCE and readouts DASH") | **CONFIRMED** | line 53 |
| `:40` "The blunt body's cd reads no Mach -- decided exception (#635)." | **QUOTE CONFIRMED, MEANING STALE (W2)** | line 40 verbatim, but the law it states no longer holds in the code |
| `:13-16` USER DECISIONS block (#679 still thinking, #664, #645's Scratch job, no VAB gating; "SHIPPED, do not re-open: Kerbin is Earth-like -- 288.15 K dry air, rho0 1.225, seven US76 levels, top 85 km (#686/#690). Shay and Laythe ride that answer (#700).") | **CONFIRMED** | 13-15 |
| `:61-69` temperature ladder; `:62` "Ten of the eleven exponentials are authored layer tables now; Titan is the one left, on purpose"; A `[x]`, B `[x]`, C/D `[~]`, D/E/F `[ ]`; `:69` "[-] Climate, humidity, rain, clouds-as-physics: disclaimed in the roadmap, out loud, forever." | **CONFIRMED** | 61-69; note the source labels line 64 `C/D [~]` and line 65 `D [ ]` (an inconsistency in the source, faithfully rendered by the doc) |
| `:1-11` header + `:7` "POSITION not order: reports/atmo_roadmap2026_11_07/atmo_roadmap.md" | **CONFIRMED** | 1, 5-7 |
| `:42` "Control surfaces: DEFLECTION ONLY, and they pay. No alpha term and no surface pitching moment => ALPHA = 0 is the ONLY pitch equilibrium for symmetric parts" | **CONFIRMED** | line 42 |
| `:43` "#645 must not undo that" (actuators.h container templates) | **CONFIRMED** | line 43 |
| `:101` #728 parked, five questions (a)-(e) | **CONFIRMED** | line 101 |
| `:112-115` "DECIDED / DEFERRED, so nobody re-files it" + "#618 flat rho0 below the datum and no water: no buoyancy, no splashdown, no water drag in src/. #623 the ceiling reads are ROCKET thrusters and an RCS-only hull reads 0.0. #594 no hull-owned authority cache (bad trade ~5.7 ms/30 s…). #656 the flight windows build rows twice a frame ON PURPOSE." | **CONFIRMED** | heading 112, quote 113 |
| `:58` "NO hidden red bar" (§5 item 9) | **CONFIRMED** | line 58 |
| "145 lines" | **WRONG (W10)** | 144 |

### The two lines the task asked about that the document does **not** quote

- "`#340` goes before ANY reentry test" → **exists**, `tmp/aero/work_order.txt:99`
  ("Integration, not the model -- #340 goes before ANY reentry test (#553 and #728 depend
  on it more than they look).").
- "`#655` … gates `#554`" → **exists**, `tmp/aero/work_order.txt:93` ("#655 NO repeatable
  aero bench … it gates #554 and it is the instrument this whole file is argued without.").
- Neither appears in `04-prior-direction.md`; the doc cites #340 only via roadmap 0.3 and
  the review's P2.9, and cites #655 without the gating claim. Not an error — just absent.

### `tmp/aero/wo_roadmap_section.txt`

| doc claim | verdict | evidence |
|---|---|---|
| `:44` "2.4 (#635) reads as a hole in the roadmap; THE LAW above records it as a DECISION (a blunt body reads no Mach, on purpose). It is an open choice that needs authored anchors, not a defect." | **CONFIRMED (quote)** | 44-45 |
| `:48-51` "Its Slice A front-loads 0.1 (five readout tickets, L)… Keep the ladder, then 0.1, then #655." | **CONFIRMED** | 49-51 (the heading is 48) |
| `:31-35` "3.1 "#425 one attitude allocator [L]" is MOSTLY LANDED … which contradicts its [L]." | **CONFIRMED** | 31-36 (drift +1) |
| `:52-55` "Do not let 2.1 (#551, one surface one law) land quietly… a data pass as much as a code pass." | **CONFIRMED** | 52-54 |
| `:22-29` "ROADMAP LINES, DELIBERATELY NOT TICKETED (yet)… 25 open tickets describing a future game is how a tracker becomes wallpaper" | **CONFIRMED** | 22-29 |

### `tmp/aero/work_order_2026_11_07_am.txt`

| doc claim | verdict | evidence |
|---|---|---|
| `:171-201` LADDER A0-A6; A0 (#412)…A5 (#543 the sound bar, "Three regimes in one continuous function each, kinked in derivative only, both edges pinned from either side") all `[x]`; A6 the payoff line, still `[ ]` | **CONFIRMED** | heading 171, A0-A5 (+A4b) 172-196 all `[x]`, A6 197-201 `[ ]`, quote 191-193 |
| `:180-181` "#625 (several authored H are guesses -- do NOT re-author one in a drive-by; it moves drag/q/jet gate/top()/bands/goldens)" | **CONFIRMED** | 180-181 verbatim |
| `:168-169` "Do not enshrine the dive as a golden" | **CONFIRMED** | 167-169 |

### `reports/hull-drag2026_11_17/hull-drag.md` (the file the task asked to locate)

| doc claim | verdict | evidence |
|---|---|---|
| file name `reports/hull-drag2026_11_17/hull-drag.md`, §5 "Why #936 (the coefficient retune) was reverted", `:316-336`, "It is the wrong lever … The tank/engine half is exactly inert once #945 lands … Layer #936 on top of #945 and the mean drops 0.438 → 0.366 (CdA 28.9 m²): two corrections for one error" | **CONFIRMED** | heading 316; "It is the wrong lever" 320; numbered half 323-326; "two corrections for one error" 328-329. §5 actually runs 316-340 (the task's ":316-342" is wider than the doc's citation; the doc's range is fine) |
| `:369-372` "`make test` does not run e2e … CI is not lint-only, but close … Nothing in the normal loop executes the battery" | **CONFIRMED with drift** | actual 371-375 (drift +2, within tolerance); quote verbatim |

### `reports/atmo-flight-review2026_11_27/README.md`

| doc claim | verdict | evidence |
|---|---|---|
| `:537-572` §7 "Sketched next steps (my suggested order)" with the P0-P3 items and the sequencing note (long blockquote) | **CONFIRMED** | heading 537; every quoted line verbatim: P0 539-544, P1 546-554, P2 556-561, P3 563-567, sequencing note 569-572 |
| `:539-545` (P0), `:560-562` (soft air top), `:569-572` (thermal ceiling) | **CONFIRMED** | as above |
| `:22-46` verdict blockquotes ("The atmosphere side is in very good shape…", "…a "good textbook" model, not yet a complete one", "The biggest gameplay gap is air-breathing propulsion", "The biggest process gap is CI… the 566 e2e cases…") | **CONFIRMED** | 22, 29-30, 37, 43-46 |
| `:37` = "biggest gameplay gap", and "#1206 is open" | **CONFIRMED** | line 37; #1206 open (Kind/Enhancement… 2026-11-26) |
| `:267-272` "**Body lift** (#1097, opt-in `body_lift`) … Only one test-fixture part ships it today (#1231 notes it is not a real catalogue part yet)" | **CONFIRMED** | 267-270 |
| `:421-422` "**Honest documentation of simplifications.** … Rare and valuable." | **CONFIRMED** | 421-422 verbatim |
| `:525` ground effect "untracked" | **CONFIRMED** | 525 |
| `:591-592` "DESIGN.md says "700+ e2e cases"; the actual count today is **566** (189 flight)" | **CONFIRMED** | 591-592 |
| `:612-614` the `--aero-sweep` reflection, quoted | **CONFIRMED** | 612-614 verbatim |
| "#775 (Rhines belts) in the review §2.4" | **CONFIRMED** | §2.4 is 141-160; "#775" appears at 158 ("a **Rhines-scale generator** (#775)") |
| review is dated 2026-11-27, and "written 5 days ago" | **CONFIRMED** | title line 1 "review, 2026-11-27"; 2026-11-27 → 2026-12-02 |
| "622 lines" | **CONFIRMED** | 621 by `wc -l` + no trailing newline = 622 |

### `reports/wind-everywhere2026_11_12/wind-everywhere.md`

| doc claim | verdict | evidence |
|---|---|---|
| `:309` "`At most one new e2e case per feature`, and none for a change I know passes." | **CONFIRMED** | 309 |
| `:304-308` "**One adversarial pass per feature, at the end, never over its own fixes.** … The waste was recursing, not reviewing." | **CONFIRMED** | 304-308 |
| `:317` "**Prefer invariants to goldens. A golden is a number with a hostage.**" | **CONFIRMED with drift** | actual **314** (317 is blank; 315-316 is the next bullet). Drift -3, at the tolerance limit |

### `res/ships/README.md`

| doc claim | verdict | evidence |
|---|---|---|
| `:3-6` "Every aero case used to be re-baselined… This file is the design… History: `git log`, tickets." | **CONFIRMED** | 3-5 (drift) |
| `:24` L/D row: "**8.1, measured off the log** … Target >= 10 either way; the lever left is the hull bill -- #558, and #1237 …" | **CONFIRMED** | line 24 |
| `:126` "This is NOT a reason to author a lower Cd: the stack is what a player builds, so the number it pays is the honest baseline." | **CONFIRMED** | 126-127 |
| `:135-137` "The jet and the glider were deleted (2026-11-01): they were rockets with wings bolted on, and their envelope cases cost more to keep than they were worth. A new airframe should be built from this recipe and get its own row here." | **CONFIRMED** | 135-137 verbatim (the source writes `2026_11_01`) |
| `:126-134` fuselage spindle (#1211) | **CONFIRMED with drift** | the deletion sentence is 129-133 ("The spindle is since deleted (#1211); the two rows it bought are kept below as measured history.") and again 148-152 |
| `:139-…` "six-step 'recipe for a new airframe'" ending "Then measure and pin: L/D, cruise speed, static margin, stall margin." | **CONFIRMED** | heading 139, steps 1-6 at 141, 156, 175, 185, 199, 200; step 6 verbatim |

### `DESIGN.md` / `QWEN.md` / `Makefile` / `e2e/README.md` / `e2e/aoa_polar.py`

| doc claim | verdict | evidence |
|---|---|---|
| DESIGN.md `:8` (#1092 physics split, "per-part silhouette aero (src/drag.h)"), `:11`, `:12`, `:25`, `:26`, `:29`, `:33`, `:34`, `:38`, `:41`, `:59` (Speculative), `:73-78` (rejected: money, weapons, flags, multiplayer, telemetry) | **CONFIRMED** | every one exact; `:55` is the "## Speculative (not ordered)" heading that `:59` sits under, and `:73` "## Rejected ideas & why" |
| DESIGN.md `:34` "now carries that conclusion **verbatim**" | **IMPRECISE (G)** | DESIGN.md:34 is a paraphrase of runway-wheels §6 (`:358-364`), not verbatim: "…a rover is a drive-force channel + motorized wheel part, not a new physics system" vs "The one missing channel is **drive** … a rover later is a part + a force term, not a new physics system" |
| QWEN.md `:3-5`, `:6`, `:7-8`, `:9`, `:11-12`, `:14`, `:16`, `:22`, `:23-25`, `:27` | **CONFIRMED** | all exact |
| `Makefile:593-596` "THE AERO BENCH (#655): one authored hull flown over a grid of alpha / beta / Mach, printing AND pinning the whole-surface law's answers" | **CONFIRMED** | 593-594 (the block runs to 597 and mentions `res/data/parts.json` + #1107) |
| `Makefile:886-894`, `:893-894`, `:886-890` (check_atmo_band on every `make test`; "a top sets shellEdge … moves the rot frame, the LowOrbit/HighOrbit cuts, every spawn bed and the atlas disk") | **CONFIRMED** | comment 885-891, commands 893-894 |
| `Makefile:755-759` (parts.json STRICT, "every number in that file comes out of gen_parts.py … **the flight model is the thing that ends up looking wrong**") | **CONFIRMED with drift** | actual **758-762**; 755-757 is the `tests:` target and its own "make && make tests" comment |
| `e2e/README.md:24-28` ("is slow … belongs to `make release` … Nothing caps or paces a run — how much e2e a change deserves is the caller's judgement, not the runner's policy.") | **CONFIRMED** | 24-27 verbatim |
| `e2e/aoa_polar.py` "#1211 asked for this before anyone quotes a shaping win ("Cd wallows across AoA 0.1..2.8 deg and any CdA delta under ~15% is noise")" | **CONFIRMED** | lines 4-5 verbatim |

### `reports/parachutes2026_09_26/parachutes.md`, `reports/runway-wheels2026_11_14/runway-wheels.md`

| doc claim | verdict | evidence |
|---|---|---|
| parachutes `:243-302`: Stage 1 "part type + deploy state (no physics yet)", Stage 2 "the drag term + deploy control", Stage 3 "feel & data" (drogue+main, chute burst), Stage 4 "touchdown integration (depends on `part-damage`)", with an explicit Exit per stage | **CONFIRMED** | heading 243; stages 245, 262, 278, 291; "Exit:" lines 258, 273, 289, 298 |
| runway-wheels `:14-17` quote block ("Status: **PLAN — no game code written.** … Everything else (rovers, retracting gear, wheel spin animation) … for them later.") | **CONFIRMED with drift** | the two quoted fragments are **not adjacent**: "Status: **PLAN — no game code written.**" is line 3; "Everything else (rovers, retracting gear, wheel spin animation) is explicitly out of scope, with hooks noted where DESIGN.md asks for them later." is 13-14. Cite `:3-14` |
| runway-wheels §6 `:356-377` and its "**Ground vehicles (wheels, suspension, brakes):** this plan *is* their foundation … The one missing channel is **drive** … Deliberately not built now." | **CONFIRMED** | heading 356, ground-vehicles bullet 358-364, section ends 377 |
| "All four stages shipped" (runway-wheels) | **WRONG (W6)** | the plan has **five** stages — `### Stage 0…Stage 4` at 195, 229, 255, 321, 345 — and §2.1's own row 5.2 correctly says "(Stages 0-4)" |

---

## B. "Four written plans, on three numbering systems"

**CONFIRMED, with naming/numbering made exact.** The four aero/atmosphere programme plans,
with their own dates:

1. `tmp/aero/atmosphere_flight_roadmap.txt` — **"Snapshot: 2026-11-05"** (line 4).
   Numbering: `STAGE 0-7` with items `N.M` (50 items) plus a recommended **Slice A/B/C**
   order (`:970-993`). Sizes `[S][M][L][XL]`.
2. `reports/atmo_roadmap2026_11_07/atmo_roadmap.md` — **2026-11-07** (dir name; line 9
   "states numbers as they measured on 2026_11_07"). Numbering: **rungs 1-15** (§5, 324-341).
   Self-described as "A statement of position, not a work order" (`:5`).
3. `tmp/aero/work_order.txt` — **"short edition, 2026_11_09 am"** (line 1), with archives
   `work_order_2026_11_02_am … _2026_11_09_pre749`. Numbering: **ladder A0-A6 (the air)**
   (in `work_order_2026_11_07_am.txt:171-201`) and **temperature ladder A-F** (`:61-69`),
   plus a now-dead **`P#`** numbering (only surviving trace: #551's comment).
4. `reports/atmo-flight-review2026_11_27/README.md` §7 — **2026-11-27** (title line 1).
   Numbering: **P0-P3**, items 1-11.

Numbering systems, named: item-`N.M`+slices / rungs `1-15` / ladder letters (`A0-A6`,
`A-F`) + `P#`/`P0-P3`. So "three" is a fair count only if `P#` (dead) and `P0-P3` (live)
are counted as one family; strictly there are **four label families**. Not worth changing,
but the doc should say which it is counting.

Two things the doc gets right and one to sharpen:

- "the newest one (2026-11-27) was never reconciled with the oldest surviving one
  (2026-11-05)" ✓ — nothing in the 11-27 review references the roadmap by item number.
  Sharpen: the **11-09** work order *did* reconcile the 11-05 roadmap — that is exactly what
  `tmp/aero/wo_roadmap_section.txt` ("FLIGHT-MODEL ROADMAP (2026_11_05) -- THE MAP, NOT THE
  LADDER", `:1-8`) is. The unreconciled pair is 11-27 ↔ everything before it.
- The doc's own §2.4 lists two more *staged plans* (parachutes 2026-09-26, runway-wheels
  2026-11-14) with numbered stages, so "four written plans" means four **programme** plans;
  one sentence saying that would head off the objection.
- `reports/ladders2026_11_21/plan.md` is a staged plan too, but it is EVA ladders, not aero
  — correctly excluded.

## C. #1097, body lift coverage, #1231

| claim | verdict | evidence |
|---|---|---|
| #1097 title verbatim, filed 2026-11-22, closed same day, `--fixed d31d98a6` | **CONFIRMED** | created `2026-11-22T06:53:19Z`, closed `2026-11-22T12:14:33Z`, `resolution: fixed by d31d98a655d10c2619aec9fc446ebea8d528bbd4`; labels Kind/Enhancement, Priority/Low, Size/L, Topic/Aero |
| the parked Newtonian bullet (in the body, section "## Alternatives considered and rejected (unchanged)") | **CONFIRMED verbatim** | body, third bullet of that section |
| "**Do NOT unify all lift onto the silhouette.** … Two laws stay: circulation lift (surfaces) + pressure/form force (bodies)." (comment 2026-11-22T08:04:39Z) | **CONFIRMED verbatim** | first comment |
| "Two law candidates for the body side: 1. Bolt-on … 2. Newtonian face integral: sum -2q (vhat.n)^2 n … **Recommendation: bolt-on first (authored anchor, gated per def), keep the Newtonian integral in reserve for when reentry Mach makes the regime blunt-dominated.**" | **CONFIRMED verbatim** | same comment |
| shipped-law quote from the close comment (2026-11-22T12:14:33Z) | **CONFIRMED verbatim** | the doc's ellipsis drops `with cosA = axisW · uhat` — honest elision |
| "repeated **verbatim** in the body's third rejected bullet" (W12) | **WRONG wording** | the body's bullet reads "Unifying all lift onto the silhouette: no — circulation lift (wings) is planform × slope(a) physics, unrecoverable from any flow-direction projection …". Same argument, different words. Drop "verbatim" |
| hull body lift shipped **opt-in** | **CONFIRMED** | `src/shipdef.h:577 double body_lift = 0.0;` (signed, loader-bounded ±3.0 per #1097's close comment); `drag.h:2111 bodyLiftCdA`; `gameui.cpp:9495` counts `body_lift != 0.0` |
| "**exactly one part (`liftbody_4m`) carries body_lift**" | **CONFIRMED** | `res/data/parts.json`: 85 parts, **1** carries `body_lift` — `liftbody_4m` at **0.65** (line 2106). NB: #1097's close comment authored it at 0.9; #1107 (`a084e336`) re-fitted it to 0.65, and #1099's comment quotes the current 0.65 |
| #1231 state and title | **CONFIRMED** | **open**, Kind/Enhancement, Priority/Low, Size/S, Topic/UI, created 2026-11-27; title exactly "The Lifting Body part in the VAB palette is a test fixture, not a ship part" |
| the open edges #1108, #1111, #1140, #1141 (open) / #1107 (closed, authoring half owed) | **CONFIRMED** | #1108 open ("VAB Aero row cannot price hull lift: buildStability walks defs, not silhouettes"), #1111 open ("The body-lift arm on a chart HIT is untested in the vehicle"), #1140 open ("Nothing checks a hull part's lift/drag pair at load: a mod's part can glide 4.7:1 with no wing"), #1141 open ("…so it beats a Newtonian plate below ~25 deg"), #1107 closed `fixed by a084e336` |

## D. §2.1 state table — 20 rows re-checked against the tracker

Method: `python3 utils/tea.py ls --state all --all` (1341 rows) plus `show --comments` for
the close reasons. Header stats **CONFIRMED**: 498 open, 63 `Topic/Aero`,
22 `Topic/Atmosphere`, 148 `Topic/Vehicle`.

| row | doc's state | tracker | verdict |
|---|---|---|---|
| 0.1 | #514 closed; #513/#507/#501/#500 open; #1106 closed, #1108 open, #1138 open | #514 closed 2026-11-17; #513/#507/#501/#500 open; #1106 closed `fixed by 37f97ef8`; #1108/#1138 open | ✓ |
| 0.2 | #655 closed 2026-11-17 | closed_at 2026-11-17 (no resolution string recorded) | ✓ |
| 0.3 | #340 open; #1270 open, #1269 closed | ✓; #1269 closed `fixed by 2ff56749`; #340 title matches the doc's gloss | ✓ |
| 0.4 | #488 open | open | ✓ |
| 0.5 | #627, #449, #628 all open | open ×3 | ✓ |
| 0.6 | #498 closed 2026-11-27; residue #1240, #1242, #1235, #1288 "(closed as docs)" | #498 closed 2026-11-27 `fixed by 9d658565` ✓; **but** #1240 open, #1242 open, #1235 closed `fixed by f8d51aa7`, #1288 closed **`superseded by 1325`** | ✗ **W14** |
| 1.1 | #625 closed | closed 2026-11-09 | ✓ |
| 1.2 | #687 closed, #724 open, #829 closed | ✓ (#687 2026-11-08; #829 2026-11-14 "A lagged world answers two ground temperatures at once") | ✓ |
| 1.3 | #688 closed; #775 | ✓ (#688 closed 2026-11-17; #775 closed 2026-11-11 "A wind column plus a spin rate can generate the latitude bands") | ✓ |
| 2.1 | #551 open since 2026-11-01 | open, created 2026-11-01 (31 days) | ✓ |
| 2.4 | "not done, contested" | #635 open, #1210 open — but the *item* has largely shipped | ✗ **W2** |
| 2.5 | #491 open; #945/#947/#1090 closed | ✓ (#945 closed 2026-11-17; #947 `fixed by 54fcb7a9`; #1090 `fixed by e5c8fea6`) | ✓ |
| 2.7 | #482, #501 open | ✓ | ✓ |
| 2.8 | #565, #562 open; #556, #570 closed | ✓ (2026-11-01 and 2026-11-02) | ✓ |
| 2.9 | #1097 closed `--fixed d31d98a6` | ✓ | ✓ |
| 3.1 | #425 open, "mostly landed" per `wo_roadmap_section.txt` | ✓ (cited file is `wo_roadmap_section.txt`, **not** `work_order.txt` — **W9**) | ✗ citation |
| 3.2 / 3.3 | #595 closed; #579 open | ✓ (#595 closed 2026-11-06) | ✓ |
| 3.6 | #1206 open, #1233 closed, #1234/#1207 open | ✓ (#1233 closed `fixed by f8d51aa7`) | ✓ |
| 4.1 / 4.2 | #553, #1099, #554 open | ✓ | ✓ |
| 5.1 | #618 closed as designed | closed 2026-11-04 (no resolution string); "CLOSED as designed" is the source's own wording, `wo_roadmap_section.txt:46` | ✓ |
| 5.4 | #1275, 5 airstrips + 3 pads on Kerbin, `d3407cac` | closed 2026-11-30 `fixed by d3407cac`; commit subject "Kerbin gets five airstrips and three pads, all survey-printed (#1275)" | ✓ (add: #1275's **Earth** half landed separately, `74466824`, twenty airfields) |
| 7.1 / 7.2 / 7.3 | #474 open, #473 open, #645 closed | ✓ | ✓ |

Also re-checked (all ✓): #1205, #716, #950, #1192, #1221, #1222, #1225, #1231, #1237,
#1239 (closed), #1254 (closed, Priority/Critical), #1258/#1261/#1290/#1293 (open),
#1136, #1328, #1353, #685, #683, #686, #682, #717 (closed), #1091, #796, #816, #611, #615.

## E. "Recommendations NOT followed" — the two the task named

1. **#936 coefficient retune (§3 item 2)** — the *report* supports the document, but **git
   does not**, and the doc should say which it is resting on:
   - `git log --grep=936` returns **no** aero commit at all (only unrelated numeric
     coincidences). There is no commit and therefore no revert commit.
   - Corroborating evidence on disk: `tmp/keep936/` exists (`485-per-surface-alpha.txt`,
     `492-elevator-trim.txt`, timestamps 2026-11-17 03:10), exactly as the hull-drag report's
     §5 tail says ("Draft kept in `tmp/keep936/`"). `utils/art/gen_parts.py` history in
     2026-11-14…19 contains no #936 change.
   - So "**applied and reverted**" is true only in the sense of *applied in the working tree
     and discarded before commit*. Reword to "applied locally and withdrawn before it
     landed (no commit; the draft survives in `tmp/keep936/`)" — otherwise a reader will
     look for a `git revert` and find nothing.
   - #936 **open** ✓ (Kind/Enhancement, Priority/Medium, Size/S, Topic/Aero); #945 **closed**
     2026-11-17 ✓.
2. **Jet and glider deleted (§3 item 7)** — **CONFIRMED**: `725bc870` (2026-11-01)
   "drop the jet and the glider, trim the suite to what pins laws, terse work order"
   deletes `res/ships/jet.json` and `res/ships/glider.json`; neither file exists in
   `res/ships/` today; corroborated by `work_order_2026_11_02_am.txt:17`
   ("jet and glider deleted (725bc87) + their cases; skiff is the template").
   The `fuselage_r*` spindle (#1211) is likewise gone from `res/data/parts.json`'s names ✓,
   with #1211 itself still **open** (2026-11-26, "A fast hull is priced by whatever sits at
   the front, and our nose caps are discs") — the doc's "Same for the `fuselage_r*` spindle
   (#1211…)" inherits the README's attribution ✓.

## F. Absence claims

| claim | verdict | command run |
|---|---|---|
| ground effect never ticketed | **CONFIRMED** | `tea.py ls --state all --all --keyword "ground effect"` → **0 hits**; review `:525` "untracked"; 02 §3 item 3 (`:331`) "no issue in either state names it" |
| oblateness/J2 never ticketed | **CONFIRMED** | `--keyword oblateness` → **0 hits**; `--keyword J2` → 4 hits, all unrelated (#910, #907, #758, #678, all closed) |
| gusts never ticketed (W11) | **CONFIRMED in substance, WRONG as phrased** | `--keyword gust` → **1 hit**: closed **#552** ("The air is one exponential: no temperature, no pressure, no speed of sound"), which only mentions gusts in its body. Say "no issue *about* gusts; the one keyword hit, closed #552, is not a gust ticket". 02 §3 item 9 (`:339`) is the gust entry ✓ |
| flaps/camber never ticketed (2.11) | **CONFIRMED** | `--keyword camber` → 0 hits; `--keyword flap` → 11 hits, none of them a camber/flap law (#505/#494/#454 are control-surface tickets, the rest are "SoI flap") |
| "the 16 items in 02 §3" | **CONFIRMED** | §3 (`:323`) runs to `:350` with exactly 16 numbered items; §3.1 roll damping/dihedral, §3.3 ground effect, §3.4 rotorcraft, §3.5 propellers, §3.6 camber, §3.9 gusts — the doc's cross-refs all land on the right items |
| `--aero-sweep` "still unbuilt and unticketed" | **CONFIRMED** | `--keyword aero-sweep` → 1 hit (#655, body only); no `--aero-sweep` flag exists |

## G. Misattribution / dating / gloss

- **W9** — §2.1 row 3.1 cites "`work_order :34`" for text that lives in
  `tmp/aero/wo_roadmap_section.txt:31-36` (the doc cites that file correctly in §3 item 5).
  `work_order.txt:34` is the "A log column must be MEASURED or recomputed, never both" bullet.
- **W1** — §6 item 3 mis-glosses roadmap `:999-1000`.
- **W2** — §2.1 (2.4 + the score line) and §6 item 5 treat a 2026-11-09 law line as live
  when the code moved on 2026-11-26.
- **W12** — "repeated verbatim in the body" for #1097's silhouette bullet.
- **W10** — three of the four "documents read in full" line counts are one too high.
- **W14** — "(closed as docs)" applied to a set that spans two open tickets and one
  `superseded` close.
- **W15** — #796 ("The air under a hull is looked up several times per tick at the same
  place", Size/S) is a **caching/perf** ticket, not evidence of scattered air-data readout
  work in row 1.6. Drop it or relabel.
- **W4** — "the five newest Critical/High flight bugs" lists four; the fifth is **#1262**.
- **W6** — runway-wheels "All four stages shipped" vs its five stages.
- **W11** — the gust keyword claim ("finds no such issue") vs one hit.
- DESIGN.md `:34` "verbatim" (above) and the §1.4 silent elision of `work_order.txt:57`'s
  tail are gloss/format nits, not factual errors.
- The doc's §2.1 score line "~40 items" inherits `wo_roadmap_section.txt:5`'s own error
  (the roadmap has 50 items) — see W3.
- Dates: every date the document assigns (roadmap 2026-11-05, atmo_roadmap 2026-11-07,
  work order 2026-11-09 short edition, review 2026-11-27, parachutes 2026-09-26,
  runway-wheels 2026-11-14, #551 comment 2026-11-01, jet/glider deletion 2026-11-01,
  #1097 filed+closed 2026-11-22, #1231 2026-11-27, #1099 2026-11-22, #929 considered
  2026-11-16, #1353 2026-12-02) **checks out**.

---

## WRONG — the parent must fix these in place

1. **W1 (meaning changed).** §6 item 3: `atmosphere_flight_roadmap.txt:999-1000` says
   "Slice B changes the lift and drag laws; **doing it before the atmosphere decision**
   would force two re-baselines" — not "Slice B before Slice C". Re-word the claim.
2. **W2 (stale decision presented as live; biggest one).** Roadmap **2.4 has largely
   shipped**: #635 landed in five commits on 2026-11-26 — `dfe7c775` (seam), `2926de54`
   (hash + pins), `a895331d` ("The hull pays for the speed it is making; a fuselage's nose
   most of all (#635)" — authors the second anchor set for **68 of 87 parts**, measured by
   the Newtonian face integral over each shipped mesh, skiff_trim Cd 0.379 → 0.484 at
   Mach 4.4), `a326e3a6`, `ca3be061`. Live today: `drag.h:486 regimeMix`,
   `SilhouetteMemo::cdNumSup`, `vehicle.cpp:5035 mixAnchor(hullMix, bill.cdNum, bill.cdNumSup)`;
   **62 of 85** parts in `res/data/parts.json` author `drag_forward_sup/drag_side_sup/drag_backward_sup`.
   So: mark 2.4 **landed-but-open** (#635 stays open; `liftbody_4m` is deliberately absent
   from `DRAG_CD_SUP` because #1107 solved its glide as a pair and `body_lift` is
   regime-blind — #1210), state that **`work_order.txt:40` ("The blunt body's cd reads no
   Mach — decided exception (#635)", written 2026-11-09) is itself stale**, and rewrite
   §2.1's "a standing decision on one (Mach-independent blunt cd)" and §6 item 5's
   "will collide with a recorded decision" accordingly — the collision is now with
   **the join's shape** (#1210: a step, not a ramp) and with the pair-fitting rule, not
   with a "no Mach" decision.
3. **W3 (arithmetic + inherited error).** §2.1 score line: the roadmap has **50 items**
   (index `:95-102`: 6+6+12+8+5+4+4+5), not "~40" (that figure is `wo_roadmap_section.txt:5`'s
   own slip). By the doc's own table the buckets are **10 landed** (0.2, 0.6, 1.1, 1.2, 1.3,
   2.9, 3.2, 5.2, 5.4, 7.3) **+2 half-landed** (3.1, 3.6), 4 partial (0.1, 1.6, 2.5, 2.8),
   **5 refused/deferred/disclaimed** (1.5, 2.12, 3.8, 4.5, 5.1), **15 never filed**,
   **1 contested** (2.4) and **13 ticketed-but-undone** (0.3, 0.4, 0.5, 2.1, 2.2, 2.3, 2.6,
   2.7, 3.3, 4.1, 4.2, 7.1, 7.2) — the last bucket is missing from the score line entirely.
4. **W4 (count).** §6 item 2: "the five newest Critical/High flight bugs" lists four;
   add **#1262** ("The ground under the gear switches surface mid-run when the async terr…",
   open, Kind/Bug, Priority/High, Size/M, Topic/Vehicle, 2026-11-29).
5. **W6 (count).** §2.4 runway-wheels "**All four stages shipped**" → five stages
   (Stage 0-4, `:195, :229, :255, :321, :345`); §2.1 row 5.2 already says "Stages 0-4".
6. **W9 (file misattribution).** §2.1 row 3.1 "work_order `:34`" → the quote is
   `tmp/aero/wo_roadmap_section.txt:31-36`.
7. **W10 (line counts).** `atmosphere_flight_roadmap.txt` **1026** (not 1027),
   `work_order.txt` **144** (not 145), `atmo_roadmap.md` **698** (not 699);
   the review's 622 ✓. Note the roadmap count error is inherited from
   `wo_roadmap_section.txt:5` — worth recording so nobody "corrects" it back.
8. **W14 (close reasons).** §2.1 row 0.6 "…#1240, #1242, #1235, #1288 (closed as docs)":
   #1240 and #1242 are **open**; #1235 closed `fixed by f8d51aa7`; #1288 closed
   **`superseded by 1325`**. Bind "(closed as docs)" to #1235 only and state #1288's reason.
9. **W11 (over-strict absence).** §2.1 row 1.4 "`tea.py ls --keyword gust` finds no such
   issue" → the search returns **1 hit (closed #552)**; re-word to "no issue *about* gusts".
   Same care for 2.11 (`camber` → 0 hits; `flap` → 11 hits, none of them a flap law).

## Also worth patching (not strictly WRONG)

- **W12** — §4: drop "verbatim"; the body's third bullet restates the comment differently
  ("Unifying all lift onto the silhouette: no — circulation lift (wings) is planform ×
  slope(a) physics…").
- **W15** — §2.1 row 1.6: #796 is a caching/perf ticket; it does not evidence scattered
  air-data readouts.
- §3 item 2: say explicitly that the #936 retune **never got a commit** (no `git revert`
  exists; the draft survives in `tmp/keep936/`, 2026-11-17) — see §E.1.
- Drift to fix for citation hygiene: `Makefile:755-759` → **758-762**;
  `wind-everywhere.md:317` → **314**; `hull-drag.md:369-372` → **371-375**;
  `runway-wheels.md:14-17` → **:3-14** (the quote splices line 3 and lines 13-14);
  roadmap `:86-88` → 86-89; `:479` risk line → 477-478; `wo_roadmap_section.txt:31-35` → 31-36.
- §B: name the four plans explicitly with dates (the headline currently leaves it to §2),
  and note that the 11-09 work order *did* reconcile the 11-05 roadmap
  (`tmp/aero/wo_roadmap_section.txt`) — the unreconciled pair is 11-27 ↔ everything older.
- §2.1 row 5.4: add that #1275's **Earth** half landed too (`74466824`, twenty airfields),
  so "authored launch sites + runways" is not Kerbin-only.

## Everything else

The document's core thesis — that the direction is already written down in several
incompatible numbering systems, that the refusals are recorded in the tracker rather than
in memory, and that #1097/#1099/#929/#473/#635 carry explicit "do not do this" text — is
**well supported**. The quoted material is essentially all real, all correctly located
modulo the drift listed above, and the tracker states are accurate across 60+ checked
issues. The substantive corrections concentrate in one place: the Mach-dependent body-drag
story (#635) has moved since the 2026-11-09 work order wrote its "decided exception", and
the document repeats that line as if it were still current.

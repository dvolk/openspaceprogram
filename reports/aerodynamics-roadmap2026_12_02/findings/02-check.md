# Finding 02 - fact-check of `02-tracker-inventory.md`

Checked 2026-12-02 against the live tracker (`python3 utils/tea.py ls/show`, read-only) and against `src/`,
`tests/` and `tmp/aero*/`. The document was **not** edited. Verdicts: CONFIRMED / WRONG (right value given) /
UNSUPPORTED / STALE.

**Snapshot caveat that explains most near-misses.** The document's own provenance dump
(`tmp/aero_inv/all_issues.json`, written 08:41) contains exactly **1340** issues and reproduces *every* section-1
tally in the document exactly. The live tracker now returns **1341**: one issue, **#1353**
("Is our aerodynamics system fitted to a game where players can place parts arbitrarily", open, `Priority/High`,
`Kind/Documentation`, `Size/L`, `Topic/Aero`, `Topic/Vehicle`), was created **2026-12-02T09:05:01Z**, after the
sweep. So the tallies are CONFIRMED-AT-SNAPSHOT and the live deltas are drift, not arithmetic error.

Commands used for A (re-run verbatim):
`python3 utils/tea.py ls --state all --all > tmp/fc02/all.json` then counted the `labels` arrays by hand
(the document's own stated method; there is no `--label` flag). Section-1 methodology sweeps re-run in full:
30 keyword sweeps (`--keyword aero … landing`) deduped by `index`.

## A. Section 1 headline tallies

| measure (doc claim) | doc | provenance snapshot (08:41) | live tracker (now) | verdict |
|---|---|---|---|---|
| issues in the tracker | 1340 | 1340 | **1341** | CONFIRMED at snapshot; live +1 = #1353 |
| carrying `Topic/Aero` | **107** (62 open, 45 closed) | 107 (62/45) | **108 (63 open, 45 closed)** | CONFIRMED at snapshot; live +1 |
| open `Topic/Aero` by priority | 11 High, 34 Medium, 17 Low | 11 / 34 / 17 | **12** / 34 / 17 | CONFIRMED at snapshot; live High = 12 |
| open `Topic/Aero` by kind | 33 Bug, 27 Enhancement, 1 Testing, 1 Feature | identical (sums 62) | same + **1 Kind/Documentation** (sums 63) | CONFIRMED at snapshot |
| carrying `Topic/Atmosphere` | 66 (22 open, 44 closed) | 66 (22/44) | **66 (22/44) unchanged** | CONFIRMED |
| rows in the table below | 197 (107 aero + 90 un-labelled) | — | **197 rows, 197 distinct; 107 aero ∩ table + 90 un-labelled** | CONFIRMED exactly |
| 725 distinct issues answered ≥1 keyword | 725 | — | **725** from the 30 *named* keywords | CONFIRMED exactly |
| 174 issues read (92 open + 82 closed) | 174 | provenance dumps: **92** distinct open (`open_a/b/c.txt`), **82** closed (`closed_a/b.txt`) = 174 | — | CONFIRMED |
| "33 keywords" | 33 | the sentence names **30** ("and a few ad-hoc ones"); 725 reproduces from the 30 named | — | loose wording, number fine |
| "all 107 `Topic/Aero` tabled" | — | the only `Topic/Aero` issue not in the table is **#1353** | — | CONFIRMED |

## B. Row accuracy (state / priority / size / verbatim title)

- Task list of 143 numbers: **141 of 143 verified exactly** — state, priority label, size label and title string
  all match the tracker. Zero mismatches.
- **Two of the 143 are not in the document at all**: **#1201** and **#1353** (grep for those numbers returns no
  hit anywhere in the file, table or prose). Nothing to compare; see F.6/F.5 for whether that is a gap.
- Extended check beyond the task list: **all 197 table rows** match the tracker on state, priority, size and
  verbatim title — 0 mismatches.
- The **† convention is consistent on all 197 rows**: every † row lacks `Topic/Aero`, every un-† row carries it.
  No row is mis-†'d.
- No issue appears twice in the table (197 rows, 197 distinct indices).

## C. Section 4 dependency quotes

Ten spot-checked as required (body/comments via `tea.py show <idx> --comments`), then **all 35 quoted strings in
section 4 (30 issues)** were checked mechanically (whitespace/markdown/×-² normalization; ellipses split into
segments):

| # | verdict |
|---|---|
| #551 (comment) | PASS - verbatim, and it is in a comment, as the doc labels it |
| #555 (comment) ×2 | PASS - verbatim, both in comments as labelled |
| #513 | PASS - verbatim in body |
| #507 | PASS - verbatim |
| #501 | PASS - verbatim |
| #1101 | PASS - verbatim |
| #1140 | PASS - verbatim |
| #1210 | PASS - verbatim |
| #929 | PASS - verbatim |
| #1332 | PASS - verbatim except the doc's ASCII `x`/`m2` for the issue's `×`/`m²` |

Beyond those ten, **31 of 35** matched verbatim. The remaining four are near-verbatim, all with the doc's own
editing marks:

- **#884** — the tail sentence exists; the doc ends it with a period where the issue continues
  `…when you arrive), and the fact that shipped Kerbin has no air platform…`. Punctuation-only. PASS.
- **#1236** — the sentence exists as the comment's section **heading** `## A quarter of the bill this ticket's
  engine is fighting is a drag-law artifact (#1237)` (no terminal period). PASS.
- **#1328** — bracketed tail changes the words: tracker says *"tuned against a number **whose source nobody can
  name**"*; doc renders *"a number wh[ich does not close]"*. The bracket convention flags the edit, but this one
  substitutes a gloss rather than truncating. Near-verbatim.
- **#482** (comment) — same shape: tracker says *"A fixed fin behind the CG is **what the axis is missing**"*;
  doc renders *"…is wh[at is needed]"*. Near-verbatim.

Attribution labels (`(comment)` vs body) were checked for the ones the doc labels and are correct (#551, #555,
#716, #482, #884, #1236 quotes all live in comments).

## D. Section 3 gap claims (absence claims)

| claim | result | verdict |
|---|---|---|
| (1) `ls --state all --all --keyword rotor` returns 0 | `[]` (also `--keyword autorot` → `[]`) | CONFIRMED |
| (1) `--keyword prop` returns "only Kepler propagation and part properties" | 10 hits (#939, #933, #928, #675, #550, #543, #531, #529, #372, #371). None is a propeller/rotor-disk ticket — **but** the matched words are `propellant`/`propSpent`/`prop`/`propagates`; **not one** of the ten contains `propert*`, and only #543 is propagation | WRONG as worded (substance right) |
| (2) no issue in either state names ground effect | `--keyword "ground effect"` → `[]`; no title among all 1341 contains "ground effect" (case-insensitive over the full `ls` dump) | CONFIRMED |
| (3) `grep -c "pitching moment" src/` is 0 | 0 matches (0 even case-insensitive) | CONFIRMED |
| (4) camber / turbulence / wetted / reynolds / skin friction in `src/` all 0 | 0 / 0 (`turbulen` also 0) / 0 / 0 / 0 (`skin[ _]friction` also 0) | CONFIRMED |
| (5) `grep -rni "ground effect" src/` empty; the `cushion` hits are suspension | empty; exactly **5** `cushion` lines — `wheel.h:51,73,124`, `vehicle.cpp:8317`, `shipdef.h:658` — all strut/suspension, and `wheel.h:51` reads "~0.29 m of nose cushion" as quoted | CONFIRMED |
| (6) only `roto` matches in `src/` are lastAeroTorque/prototype | `grep -rni roto src/` → **11 lines = 7 `lastAeroTorque` + 4 `prototype`** (no line is both); case-**sensitive** `grep -rn roto src/` → 4 (the `prototype`s), `grep -rn rotor src/` → 0 | §3.4 CONFIRMED as written; the table's "**the seven** case-insensitive 'roto' hits are **all** `lastAeroTorque`" is WRONG (11 case-insensitive hits; 7 is only the lastAeroTorque count) and contradicts §3.4 |

Bonus (falsifiable code citations in section 3, all verified at the exact cited lines):
`drag.h:472` and `drag.h:2596` ("#487's rate damping"), `drag.h:852` (`localFlow`), `drag.h:746` ("rolls a chord
but cannot sweep it in plan view"), `drag.h:1798-1800` and `drag.h:1830` (the two flap comments),
`drag.h:2283` ("The air a duct this size actually moves [kg/s]. An ideal actuator disc sits in a"),
`drag.h:2015` (`partCd`, the doc's own "current tree" line ref), `src/vehicle.cpp:4630-4637` (the gust clause and
the shear numbers `1.5e-3 m/s at r = 5 m`, `0.015 % of q at 80 m/s`). Also confirmed in issue bodies: #487's
"(c * rate) at the surface", #555's "Optional follow-ups, investigate later: sweep and taper", #453's "mounting
incidence, wash, and a flipped or swept wing are physical rather than decorative", #513's "Wrong for a swept or
tapered planform", #551's interference-pair sentence, #558's "(or a skin-friction figure on its wetted area)",
#1242's dutch-roll/`no yaw damper` aside, #566's "adverse yaw", #1258's dihedral probe row ("diverges inside 5 s",
23.0), #554's "Report q (and q*S\*CL per surface) on the HUD and in --drag-log; a Max Q mark on the ascent" and
its flutter hedge, #1099's "doubles as heat/stress input", #1104's "none of those watts appear in any part's
number" + ~3x, #733's "has nowhere to be read after the flight", #1328's "~1.1 kN" vs measured 3.5 kN, #712's
"Speculative/design ticket. Do not start it before #688.", #1219's 18.01 deg / 7.5 ms / ~2400 deg/s, #588's
"roll/pitch/yaw rate for a build", and both `tmp/aero/work_order.txt` quotes ("No alpha term and no surface
pitching moment => ALPHA = 0 is the ONLY pitch equilibrium for symmetric parts").

## E. Section 5 pinned-number table (12 named rows)

| row | verdict |
|---|---|
| **#1107** — `body_lift 0.65` vs `drag_side 1.0` / `drag_forward 0.1`; closed form **1.03**, measured peak **1.0274** | CONFIRMED (the anchor values appear as separate tokens in the issue's table; 1.03 and 1.0274 both present) |
| **#1141** — CN table 0.076 / 0.134 / 0.174 / 0.689 / 1.200 qS at 10/15/18/45/90 deg; peak **1.22 qS at 80 deg** | CONFIRMED exactly, including the Newtonian `2 sin^2 a` comparison column |
| **#1109** — **SM +1.19 vs +1.00** at 22 deg; **+0.20 vs +1.00** at 45 deg | CONFIRMED verbatim: "SM +1.19 vs +1.00 true at 22 deg; +0.20 vs +1.00 at 45 deg" |
| **#1237** — body CdA **1.652 -> 2.550** (+54%), +77% `spaceplane`, +15% `skiff_trim`, `unionA = A_front + 14.2 m2 x sin(AoA)`, `FormCp` 4.72 -> 3.91 | CONFIRMED (ratio 2.550/1.652 = +54% is also self-consistent; the same 1.65/2.55/14.2 figures appear in #1236's comment) |
| **#1203** — `FormCp -0.11..-0.06 -> +0.17`, **SM +0.55 -> +0.3122**, `buildStability(skiff)` CLa 168.0, arc 40.7..79.8 -> 18.1..111.1 m/s, sideslip 5.5 -> 15.8 deg | CONFIRMED (the issue writes `−0.11 .. −0.06 m … +0.17 m on 47 of 50 rows`; §2's "+0.31" is a rounding of §5's "+0.3122", consistent) |
| **#555** — speed 76.4..78.4 -> **78.6..99.0**, altitude 6932..6997 -> **6594..6998**, induced CdA 0.29..0.87 -> **0.06..0.36** | CONFIRMED |
| **#557** — form CdA **1.63 m2** (0.53 hull + 1.10 surface profile) + 0.45 induced, **L/D 2.8** | CONFIRMED (issue also gives 0.184 m2 of that induced as the two 12-deg tabs, L/D "2.8:1 in powered cruise (was 3.5:1 before #455)") |
| **#694** — README **L/D 8.6 / 8.64** vs the **7.3** the log implies | CONFIRMED |
| **#947 / #1239** — band `-3.6 < sidecp < -1.2`, already broken by a creep to **-0.94** | CONFIRMED, but note the band and the -0.94 creep are in **#1239's** body (6 × `-3.6`, 4 × `-1.2`, 5 × `-0.94`); #947 itself only names `sidecp=`. The row's "#947 / #1239" attribution makes this correct |
| **#1140** — pair-guard ceiling `body_lift / (2 sqrt(drag_side x drag_forward))`, counter-example glide **4.74** | CONFIRMED |
| **#1142** — `Ld=0.01`, `BodyCdA=+0.10`, `max(cd) >= 0.9995` (true 0.9997), tail floor already moved **0.5 -> 0.05** | CONFIRMED verbatim, including "The tail floor had to move 0.5 -> 0.05 in #1107 (a084e336)" |
| **#1110** — **24 bytes/part/node, ~4.6 MB, ~2.9k allocs at 200 parts** | CONFIRMED verbatim: "24 extra bytes per part per node, three extra heap allocations per filled node, ~4.6 MB and ~2.9k allocations at 200 parts and a full 31x31 chart" |

Additional section-5 rows spot-checked beyond the 12: **#1336** (body is 55 characters — "no body beyond its one
line" and the quoted trigger line are both true), **#1097** (refusal pinned at `tests/test_aerosweep.cpp:850`
verbatim "a fully exposed hull pays no crossflow normal force, blended or not"; the issue writes the kernel as
`sin(a)·cos(a)`), **#1111** (`lastBodyCpLever`, `~1e-3 m`), **#1108** (both VAB spellings `CLa 0.0 SM -` and
`CLa>0 SM +0.00`, `res/ships/liftbody.json`, `buildStability`).

## F. Things that look wrong, double-counted or mis-themed

1. **Double-listed exclusions — #795 and #855.** Section 1 says the air-catalogue family
   "(… #788-#795 … #854, #855)" is "deliberately *not* tabled", but **both #795** ("Two same-sized wind bands that
   overlap get blended…") and **#855** ("A wind latitude this file cannot read makes its band vanish") **have rows**
   in the table, under "Wind and moving air". The 197 = 107 + 90 arithmetic counts each once, so the fix is the
   exclusion sentence (drop #795 and #855 from the range list, or note that the two wind-law ones are tabled).
2. **`roto` count is wrong and self-contradictory.** The rotors row says "the seven case-insensitive 'roto' hits
   are all `lastAeroTorque`". Reality: 11 case-insensitive `roto` lines in `src/` — 7 `lastAeroTorque` + 4
   `prototype`. Section 3.4 states the correct identity; make the table agree with it ("7 `lastAeroTorque` + 4
   `prototype`"). When rewriting it, state the grep flags and say what the hits really are: all 7 match only because
   case-folding turns `aeroTORque` into `…rotor…` (`grep -rniE "rotor|propeller|autorot" src/` returns exactly those
   7 lines and nothing else), and the 4 `prototype` hits are unrelated star-field/autopilot comment prose. In other
   words **no rotor, propeller or autorotation code exists**, which is the claim the row is trying to make.
3. **`--keyword prop` mischaracterised (twice).** The ten hits match `propellant`/`propSpent`/`prop`/`propagates`;
   no hit contains "propert*", and only #543 is Kepler propagation. "only Kepler propagation and part properties"
   should read "only propellant/propagation/`prop` identifiers".
4. **"33 keywords" names 30.** The sentence lists 30 plus "a few ad-hoc ones"; the 725 figure reproduces exactly
   from the 30 named. Say 30 named (+3 ad-hoc) if the count is going to be quoted.
5. **Stale against the live tracker: #1353 exists now** (open, High, `Topic/Aero`, created 09:05Z — after the
   08:41 sweep). Live counts are 1341 total / 108 aero / 63 open / 12 High, and the table's 197 rows no longer cover
   "all `Topic/Aero`". This is the aero ticket most directly about *which parts produce lift*, i.e. the very question
   this roadmap is written around, so it is worth a row (or a "written after the sweep" note) rather than silence.
6. **#1201 is never mentioned.** "Twenty e2e cases fail on master even run one at a time" (open, High, Kind/Testing,
   Size/L, created 2026-11-26 — inside the document's window). Section 5 is entirely a census of e2e/log pins; that
   ticket conditions whether those pins can be trusted at all, so its absence from section 3/5 is a defensible gap
   worth at least one sentence.
7. **Jet-energy tickets sit outside the jets theme.** #1234 ("--exhaust-scale lets a jet outrun the energy cap
   #1206 just added"), #1236 and #1332 are tabled under "Stability, trim and handling qualities", while
   "Propulsion-airframe: jets, intakes, energy" carries #1206/#1207/#1233/#1235. #1234 names #1206 in its own title,
   so the split is at least inconsistent; consider moving those three (they are thrust/energy tickets that show up
   as handling symptoms).
8. **Stale/self-contradictory Stage-0 claim.** The #655 bullet ends "It is the only Stage-0 item with no ticket",
   but `tmp/aero/atmosphere_flight_roadmap.txt:145` says `0.2 Tickets: (unticketed; …)` while `work_order.txt:93`
   already lists `#655 NO repeatable aero bench` — i.e. **#655 is that ticket now** (the other Stage-0 items do carry
   tickets: 0.1 #514/#513/#507/#501/#500, 0.3 #340, 0.4 #488, 0.5 #627/#449/#628, 0.6 #498). Reword as "the roadmap
   still shows 0.2 as unticketed; #655 is that ticket".
9. **Bracketed tails that paraphrase rather than quote** (see C): #1328 `…a number wh[ich does not close]` vs the
   issue's "a number whose source nobody can name"; #482 `…is wh[at is needed]` vs "is what the axis is missing".
   Both read as elisions, so they silently substitute the doc's gloss for the ticket's claim.
10. **Paraphrase-only nits (not errors).** §2 #501's column says the fin contributes "EXACTLY 0.0 to pitch SM"; the
    tracker says "0.0 to CLa and 0.0 to the pitch lever". §2/§5 #1097 render the issue's `sin(a)·cos(a)` as
    `sin a cos a`. Both are unquoted compressions and match in substance.
11. **Confirmed-absent problems:** no duplicate table rows; no stale "closed" claim anywhere (all 197 states match);
    the †/label rule holds; "the thinnest theme: one open parachute ticket" is true (#1029 is the only parachute
    issue in either state); the excluded HUD family (#1341-#1352) is mixed open/closed and none of it is
    `Topic/Aero`, so excluding it does not disturb the aero tallies.

---

**Second pass.** An independent agent re-derived items A.1 (tallies, live and snapshot, with the delta isolated to
#1353), F.1 (only #795 and #855 intersect the exclusion list), D.6 (the 7 + 4 `roto` split), D.1 (the ten `prop`
hits and their match words) and B (197 rows, raw-title-strict comparison: 0 mismatches, 90 † = the 90
non-`Topic/Aero` rows). All CONFIRMED; it supplied the grep-flag correction folded into D.6 and F.2 above.
The inventory document itself was not modified (md5 unchanged), and only `ls`/`show` were ever run against the
tracker. Scratch data: `tmp/fc02/` (this pass) and `tmp/fc02v/` (second pass).

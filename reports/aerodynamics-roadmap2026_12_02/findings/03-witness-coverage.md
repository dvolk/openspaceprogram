# Finding 03 - how aerodynamics is tested and measured today

Produced by a read-only subagent on 2026-12-02 (it could not write files itself, so the
parent saved its verbatim output). Siblings: `01-force-pipeline.md` (the laws as code),
`02-tracker-inventory.md` (the laws as tickets). Evidence, not gospel: re-check any
file:line before quoting it in the report.

# How aerodynamics is tested and measured today

Snapshot at `04fdb411` (master, 2026-12-02). Everything below was run or read here;
commands and timings are reproduced in section 0.

## 0. What was run

| Command | Result | Wall clock |
| --- | --- | --- |
| `nice -n 19 bear -- make -j16` | incremental (2 TUs + LTO link) | 25.6 s |
| `nice -n 19 make -j16 test` | all 66 unit binaries green | 19.3 s (warm tree; ~25 s with a rebuild) |
| `./build/linux-v2-znver3/tests/test_drag` | `13969 checks, 0 failures` | 5 ms |
| `./build/linux-v2-znver3/tests/test_aerosweep` | `369 checks, 0 failures`, 70 `[sweep]` rows | 17 ms |
| `./build/linux-v2-znver3/tests/test_stability` | `all tests passed` | 8 ms |
| `nice -n 19 python3 e2e/run.py --jobs 2 static-margin skiff-trim-and-weathervane chute-terminal hidden-body-normal-force elevator-trim` | `5/5 passed` | 16.8 s |

That rebuild is never free even when nothing changed: `src/version.h: version` hangs off
a phony target and `$(OBJDIR)/gameui.o $(OBJDIR)/cli.o: src/version.h` (Makefile:325-328)
recompiles the two biggest translation units on every build.

## 1. Unit-test inventory (aero)

| File | Lines | `static void test_*` | Checks at runtime | Reads `res/`? |
| --- | --- | --- | --- | --- |
| `/home/ubuntu/openspaceprogram/tests/test_drag.cpp` | 4811 | 42 | 13969 | no (only prose refs at :79, :4661) |
| `/home/ubuntu/openspaceprogram/tests/test_aerosweep.cpp` | 2101 | 16 | 369 | yes — `res/data/parts.json` at :1467, :1736 |
| `/home/ubuntu/openspaceprogram/tests/test_stability.cpp` | 199 | 5 | 22 (macro `CHECK`) | yes — `res/data/parts.json`, `res/ships/skiff.json`, `res/ships/racer.json` |

Aero-adjacent files that touch `drag.h` entry points: `tests/test_jet.cpp` (9 funcs,
`jetEngine`), `tests/test_thrust.cpp` (10 funcs, `jetEngine`), `tests/test_authority.cpp`
(34 funcs, `applyAeroForce`/`surfaceFormCdA`), `tests/test_scenarios.cpp`
(`check_air`, `check_wind`, `check_spawn_attitude`, `check_flying_beds` — reads
`res/systems/*.json`), `tests/test_surfmap.cpp` (`windAt`), `tests/test_shipload.cpp`
(`liftCurve`).

### test_drag.cpp — 42 functions, all LAWS

Every fixture is hand-built; the catalogue is never opened, so nothing here reddens when
an authored number moves.

| # | Function (line) | One-line claim | Law / fitted |
| --- | --- | --- | --- |
| 1 | `density` (69) | Air is rho0 flat at and below the datum | law |
| 2 | `densityTop` (128) | `DragAtmosphere` stops at (rho0, H, top); no world-gravity default | law |
| 3 | `air_thermodynamics` (176) | `T=gHM/R`, `p=rho g H`, `a=sqrt(gamma g H)` must disagree, not agree | law |
| 4 | `layered_atmosphere` (354) | 1976 standard-atmosphere layer table vs its published rows | law |
| 5 | `gravity_falloff` (641) | 1/r^2 column vs uniform-g; air top ~4x thicker | law |
| 6 | `force` (766) | `dragForce` direction, magnitude, v^2 scaling | law |
| 7 | `aeroFrame` (822) | alpha/beta out of a velocity; validity floor | law |
| 8 | `liftDirection` (912) | wing normal is out of the flow | law |
| 9 | `liftForce` (955) | \|L\| = q S cl a, sign follows a, droops past stall | law |
| 10 | `wing_lifts_up` (1004) | chain: nose above flow pushes the hull up | law |
| 11 | `partAero` (1064) | aligned mounts agree bitwise; a mount flip negates exactly | law |
| 12 | `surface_alpha_readout` (1165) | per-surface alpha axis convention (ship axes) | law |
| 13 | `alpha_readout_cell` (1458) | a refused frame must reach the printer as a dash | law |
| 14 | `neutral_point` (1505) | `liftSlopePerQ` sampled the way the force loop samples it | law |
| 15 | `surface_effectiveness` (1654) | 3 m tail: q S cl x lever per rad = 3600 N m/rad | law |
| 16 | `local_flow_sweep` (1745) | `localFlow`+`partAero`+`liftForce` on a rotating hull | law |
| 17 | `liftCurve` (1919) | linear to stall, soft droop, deep stall | law |
| 18 | `lift_slope_mach` (1973) | Prandtl-Glauert subsonic, 4/sqrt(M^2-1) supersonic | law |
| 19 | `wave_cd` (2105) | Ackeret 4(t/c)^2 inside the band, exactly zero outside | law |
| 20 | `controlForce` (2230) | authority peaks at stall and is gone by twice it (#494 droop) | law |
| 21 | `controlDeflectionSign` (2312) | mount push column decides the sign, not span/chord | law |
| 22 | `control_pair_frames` (2413) | a clocked fin's frames (cites a deleted shipped pose) | law |
| 23 | `control_rigging` (2524) | fin rig: span up, normal -right, chord +nose | law |
| 24 | `controlSurfaceVisualRot` (2719) | mesh plate convention span+X normal+Y chord+Z | law |
| 25 | `controlCl` (2795) | trim joins the command before sign and travel (#492) | law |
| 26 | `control_trim` (2816) | `controlCommandFrac` caps at travel; -0.0 is neutral | law |
| 27 | `projectedArea` (2882) | silhouette = hull of projected vertices | law |
| 28 | `zeroTolerance` (2982) | `CHECK_REL` against 0 falls back to absolute | harness/meta |
| 29 | `unionArea` (2998) | inclusion-exclusion incl. the triple overlap | law |
| 30 | `silhouetteBill` (3097) | #945 upwind-most strip credit drives the cd mean | law |
| 31 | `cp_silhouette` (3266) | silhouette centroid != vertex mean (asymmetric quad) | law |
| 32 | `partMounts` (3486) | offset read in the shared basis, not the part's | law |
| 33 | `silhouetteMemo` (3587) | bilinear memo exact on a function linear in both angles | law |
| 34 | `flowDirection` (3890) | inverse of `aeroFrame`, round-trip | law |
| 35 | `inducedCd` (3907) | `CL^2/(pi e AR)`, textbook | law |
| 36 | `crossflow_strip` (3929) | round part gains `2 r L sin a`; diagonal pays the bounding square | law |
| 37 | `body_lift_kernel` (3984) | `bodyLiftCdA` sin cos kernel, signed, end-zeroed | law |
| 38 | `partCd` (4008) | 3-anchor directional blend + regime mix | law |
| 39 | `surfaceFormCdA` (4153) | a plate's three ways to meet the flow (#559) | law (see smell below) |
| 40 | `liftingSystems` (4220) | two panels, one wing; chord-interval merge (#556) | law |
| 41 | `wind_profile` (4384) | `windAt` whole-sphere tables | law |
| 42 | `wind_generate` (4547) | three rotation regimes, "NOT the catalogue's numbers" | law |

**Smell, and it is worse than "unread":** #39's comment says "These are the catalogue's
numbers, so a drift in either shows up here" — it is a hand copy of the `wing` def
(mesh `wing_r2h2.obj`; there is no part named `wing_r2h2`) as `S 8.0, edge 0.2, cd 0.03`,
and `test_drag.cpp` never opens `res/data/parts.json`, so a catalogue drift reddens
nothing here. But 0.03 stopped being the shipped number a month ago: `parts.json` authors
the `wing` def at `drag_forward 0.01 / drag_side 1.0 / drag_backward 0.01`,
`gen_parts.py:246-254` says plainly "0.03 was the faceted plate, three times the bill",
the change landed in `a18b0d96` (2026-11-01), and `test_aerosweep.cpp:142 setSurface()`
already uses 0.01 ("The shipped plate aero numbers ... a 0.01 profile cd chordwise"). So
the two rigs now disagree with each other about what a shipped wing costs, by 3x, while
the comment still swears it is reading the catalogue. Note also that `edge 0.2` is not a
`parts.json` field at all — `PartDef::meshEdgeArea` is mesh-derived (thickness x chord) —
so it cannot drift from the catalogue either. #38 and #22/#23 have the same shape, with
still-correct copies: `test_partCd` (4008) hand-fills the capsule's 0.35/0.80/1.30, and
`test_control_pair_frames` (2413) copies `max_deflection 0.35` and stall 0.26 over an
`S 2.0 / q 1000` that are invented and a "shipped rudder pose" that `725bc870` deleted.

### test_aerosweep.cpp — 16 functions, 14 laws + 2 fitted

| Function (line) | Section header it prints | Law / fitted |
| --- | --- | --- |
| `surface_sweep` (264) | the aero bench: one wing over a grid of alpha / beta / Mach | law (composition) |
| `lift_system_merge` (432) | one tab, merged with the wing versus standing alone | law |
| `induced_sum_is_sign_blind` (480) | the same tab lifting, neutral, downloading | law |
| `hinge_travel` (537) | a control surface cannot arrive faster than its hinge (#1219) | law |
| `surface_authority_curve` (623) | a control surface's authority over its own travel | law |
| `heat_hooks` (726) | the energy hook a heating model would read, and what it misses | law |
| `body_lift` (883) | body lift: sin cos kernel, opt-in, disjoint with #947 | law |
| `body_lift_mount_flip_invariance` (1124) | an inverted mount flips cosA and ahat together | law |
| `body_lift_stays_out_of_the_surface_systems` (1188) | body lift moves no Induced; its slope joins CLa | law |
| `hull_only_build_answers_the_pair` (1278) | a hull-only build answers CLa/SM | law |
| `hull_lift_arm_is_the_projected_centroid` (1348) | the arm is the projected centroid, not the bolt | law |
| `the_lifting_body_pair_is_fitted` (1463) | **the catalog's body_lift anchors, read off res/data/parts.json** | **fitted** |
| `every_jet_affords_its_exhaust` (1732) | every jet in the catalog fills the nozzle it ships with (#1206) | **fitted** |
| `rate_column` (1855) | the same hull with a pitch rate: damping, and the pump inside the droop | law |
| `neutral_fin_alpha_gate` (1945) | a vertical fin, uncommanded and commanded by nothing | law |
| `force_resolved_on_hull_axes` (2012) | the air's force on the hull's own axes | law |

The two fitted sections pin shipped content hard: `declared == 62` parts with supersonic
anchors, `cdMul * nose_cone_r1h2.dragForwardSup() == 0.397`, `... r1h3 == 0.198`, the
broadside bill inside a real plate's 1.17-1.28, best glide `<= 1.05`, and
`CHECK_NEAR(cdMul, GameArgs{}.drag_cd, ...)` tying the test's 1.2 to the shipped
`--drag-cd` default (`src/cli.h:93`).

### test_stability.cpp — 5 functions, all shipped-content

| Function (line) | Claim | Law / fitted |
| --- | --- | --- |
| `test_shipped_against_flight` (63) | the shipped skiff reads as STABLE (`slope>0`, `margin>0`) — number pin deliberately removed | fitted (verdict only) |
| `test_crew_moves_the_pivot` (81) | one suit is `87.05 + 10.0` kg, the hull has exactly one seat, mass band +90..+105 | **fitted** |
| `test_rig_flips_the_verdict` (124) | tails +3 m costs >0.3 m of margin; wings +3 m flips the sign; slope invariant | **fitted** (bands on `skiff.json`) |
| `test_nothing_lifts_dashes` (167) | `racer.json` dashes rather than quoting a fake neutral | **fitted** |
| `test_empty_build` (178) | a zero-part build has no pivot | law |

**Roughly how many pin fitted numbers: 6 of 63** (2 in aerosweep, 4 in stability), plus
four `test_drag` cases (#39, #38, #22, #23) that hand-copy catalogue anchors without
reading them. The content
itself is pinned elsewhere: `make test-parts` runs `utils/art/gen_parts.py --check
--strict` (Makefile:763-776), which is the real anchor-drift gate — `res/data/parts.json`
is generated, and I measured `--check` passing in 0.5 s.

## 2. What the aerosweep bench actually is

#655 ("no repeatable aero bench: a law change is judged by flying one plane") was
**closed shallow** on 2026-11-17 with the comment: *"tests/test_aerosweep.cpp IS the
bench the ticket asked for -- one authored hull over an alpha / beta / Mach grid,
pinning lift, side force, the three drag bills, moment, CoP, lift slope and static margin
(c471ddd7)."* **No `--aero-sweep` CLI flag landed** — `./osp --help | grep -i aero` yields
only `--drag-cd` and `--drag-log`; there is no sweep verb in `src/cli.h`.

Mechanism (`/home/ubuntu/openspaceprogram/tests/test_aerosweep.cpp`):

- `mkAirBall()` (:82) — a hand-built `TerrainBody`, 600 km radius, g 9.81, rho0 1.225,
 H 8000, so the implied sound speed is `sqrt(gamma g H)` = 331 m/s and the sweep straddles
 Mach 0.15 / 0.30 / 0.76 / 1.51.
- `mkBoxBody` (:107) / `mkPlate` (:119) / `setSurface` (:142) — plate parts with hand-filled
 `Body::hullVerts` so the real silhouette union, cp centroid and form-drag arm run.
- `struct Bench` (:165) / `mkBench` (:177) / `launch` (:194) — a **real `Vehicle`**, `init()` builds the
 compound hull, never `enterWorld`.
- `fly(v, speed, alphaDeg, betaDeg, pitchRate)` (:214) — flow is swept by setting the
 hull's **velocity**, never its pose, then one `v->applyAeroForce(0.01, nullptr)`.
- `report(v, speed, alpha, beta)` (:229) — prints a `[sweep]` row in the shape
 `--drag-log` prints.

Run it:

```
nice -n 19 make test_aerosweep # alias: builds, then runs (Makefile:743-746)
nice -n 19 make build/linux-v2-znver3/tests/test_aerosweep # build only
nice -n 19 ./build/linux-v2-znver3/tests/test_aerosweep # run only (needs res/, run from repo root)
```

Output: 16 `== ... ==` section headers, 70 `[sweep]` rows, and about 90 more rows that
are not `[sweep]`: `[curve]` 39, `[pair]` 17, `[rate]` 16, `[sigblind]` 4, `[fuel]` 3
(the jet fitted section prints `[fuel]`, not `[pair]`), `[heat]` 3, `[hinge]` 3 (from
`hinge_travel`, which the table below counts as a **law** section), `[fin]` 3, `[axes]` 3,
`[merge]` 2; the fitted sections print
their own `[pair]` blocks on top. Everything ends `369 checks, 0 failures`. A row carries
`v alpha beta rho Mach L D Fright |tau| A Cd Profile Induced CdAtot CpL FormCp CLa SM
SideCdA SideCp BodyCdA BodyCp`.

**What it can answer:** did the whole-surface *composition* change — a pane dropping out
of its lifting system, an AR that short-circuits `inducedCd`, a regime edge moving, the
authority curve against hinge travel, the rate column's sign, the per-surface energy
hooks, the shipped body-lift pair's glide ceiling, whether every shipped jet's four
nozzle/pump/sky/fuel ceilings still add up.

**What it cannot answer:** the table is **printed, not pinned** (`report()`'s own comment:
"Printed, not pinned: the pins below name the formulas"), so a change that moves every
row but still satisfies the formulas stays green and the diff lives in a terminal nobody
saved. It is one 3-part rig for the polar grid (pod + one 8 m2 wing plate + one 2 m2
elevator tab; other sections add a fairing plate or a hull part) — the shadowing,
occlusion and intake-exposure of a real stack are not exercised. There is no wind, no chute, no gear/ground, no bank, and **no
time integration at all** (one aero pass per point), so it says nothing about a flight
path, trim convergence, or stability through a manoeuvre. The two shipped-catalogue
sections run only from the repo root and abort their own pins if `res/` is missing
(:1470-:1475 wraps the throw so the rest of the binary survives).

The closest thing to a real polar is a python tool, not the bench:
`/home/ubuntu/openspaceprogram/e2e/aoa_polar.py` (270 lines, built for #1211). It flies
the **game**, N times, one scratch hull per elevator trim:

```
nice -n 19 python3 e2e/aoa_polar.py --ship res/ships/xr2.json
nice -n 19 python3 e2e/aoa_polar.py --ship res/ships/spaceplane.json --trims=0,6,12,18 --speeds=140
nice -n 19 python3 e2e/aoa_polar.py --ship res/ships/skiff_trim.json --trims=12 --speeds=85 \
 --steps 24000 --window 60,400 --csv tmp/skiff.csv # a settled glide's L/D
nice -n 19 python3 e2e/aoa_polar.py --ship res/ships/xr2.json --trims=12 --lever 0.4 --steps 4800
```

It prints one row per trim: `trim AoA hold n Mach |v| Cd A body Profile SideCdA Induced
TOTAL L/D SM |tau|`, plus an optional `--csv` of every `[drag]` row, and it composes the
bill the way `tick.cpp` means it (`1.2 x Cd x A + Profile + Induced`, `--parts` lets you
A/B one catalogue inside one binary). Its own header lists the traps it was built around:
`--sim-press START,0,X` does nothing, real `--kill-rot` pins attitude while AoA drifts,
`aoa=` on `--startship` only sets the spawn attitude (#569), and trimming ailerons/rudders
as well skews Cd by +0.055. `e2e/aero_quant.py` (285 lines) is the older sibling: prograde
vs broadside area, terminal velocity, tumble flag, boost budget.

## 3. e2e aero coverage

- **664** case files total (`e2e/cases/*/*.txt`); **260** under `flight/`.
- **59** pass `--drag-log` in an `ARGS` line.
- **45** actually read aero log rows: **43** mention `[drag]`, and six files mention
 `[surface]` or `[ctrl]` — `flight/730-...`, `flight/485-per-surface-alpha`,
 `flight/1326-a-...` and `ui/734-wing-card-holds-its-numbers` for `[surface]`,
 `flight/1219-a-hinge-cannot-snap-past-its-rate` and `ui/492-part-window-trim` for
 `[ctrl]`. Exactly two of those six (`1219-a`, `ui/492`) do not also mention `[drag]`,
 which is what makes the union 45.
 17 pass `--drag-log` but never assert an aero column (RCS cases, `150`/`152` chute,
 `770-runway-brake-at-10x`, `665-barometer`) — the flag is only there as a witness.
- KIND split of those 45: **golden 14 / invariant 27 / harness 4**.
- Parsers: `e2e/run.py:739` `DRAG_RE` (~40 optional tail groups), `:862` `CTRL_ITEM_RE`,
 `:874` `SURFACE_ITEM_RE`. `flight/498-surface-prograde` reads `[orbinfo]` (`aprg=` vs
 `prg=`), not `[drag]`, which is why it is invisible to a `[drag]` grep.

Grouped by the law or flight behaviour witnessed:

| Group | Cases |
| --- | --- |
| Lift, trim, static margin, neutral point | `flight/454-static-margin`, `flight/490-skiff-trim-and-weathervane`, `flight/492-elevator-trim`, `flight/485-per-surface-alpha`, `flight/1211-held-alpha-polar-of-the-xr2`, `flight/1223-a-start-ship-spawns-at-an-angle-of-attack`, `flight/395-surface-aoa-readout`, `ui/492-part-window-trim`, `flight/498-surface-prograde` |
| Drag, silhouette union, hidden-part partition | `flight/560-parked-hull-bills-nothing`, `flight/1305-b-stowing-gear-sheds-its-wheels-not-its-mass`, `flight/1097-a-wingless-lifting-body`, `flight/1221-drag-row-names-the-speed-it-billed`, `flight/1211`, `flight/490` |
| Crossflow normal force + yaw weathervane | `flight/947-a-hidden-body-normal-force`, `flight/1290-a-...which-way-across-the-hull...`, `flight/1290-b-...pointed-into-the-wind...`, `flight/485` (fin angle == Beta), `flight/490` (Beta settle) |
| Torque/force resolved on hull axes | `flight/1258-drag-row-splits-its-torque-onto-the-hulls-axes`, `flight/1290-a/b` |
| Chute | `flight/151-chute-terminal`, `flight/150-chute-deploy`, `flight/152-chute-flip` |
| Jets / air-breathing | `flight/1206-xr2-throttle-open-envelope`, `ui/1207-jet-card-says-why-it-makes-what-it-makes`, `flight/947-a` (its ascent has a jet running) |
| Atmosphere profile, reentry-ish, vacuum | `flight/245-air-below-datum`, `flight/98-atmo-top`, `flight/631-earth-air-in-flight`, `science/125-jool-shell-vacuum`, `science/667-thermometer-instrument`, `ui/1115-a-part-card-dashes-in-vacuum` |
| Ground roll / gear / runway (aero-adjacent) | `flight/1258`, `flight/1305-a`, `flight/850-runway-rest`, `flight/859-platform-drifts`, `flight/1184-parked-lander-holds-at-warp-10`, `flight/1322-a`, `flight/1236-xr2-takes-off-and-holds-its-line`, `save/1305-c` |
| Autopilot and control authority in air | `flight/96-tvc-slew-prograde`, `flight/498-air-hold-arrives-from-the-keyboard`, `flight/498-air-retrograde-aims-behind-the-nose`, `flight/563-roll-ailerons`, `flight/1219-a-hinge-cannot-snap-past-its-rate`, `flight/498-air-prograde-hold-versus-the-orbital-hold` |
| Per-part energy / wattage readouts | `flight/730-the-air-bills-each-surface-in-watts`, `ui/734-wing-card-holds-its-numbers`, `ui/1115` |
| Harness / meta | `flight/1326-a-two-runs-of-one-command-answer-the-same-rows` (`RUNS 2`), `flight/448`, `flight/472`, `harness/666`, `harness/662` |

**The cases whose numbers are welded to the shipped part catalogue** — these are what a
lift-coverage change breaks:

- `e2e/cases/flight/490-skiff-trim-and-weathervane.txt` — mass `568.11 +/- 1.0`, `sm`
 0.51..0.59, `cd` 0.36..0.40, `a` 0.78..0.83, `profile` 0.43..0.50, `induced` >0.08 and
 <0.16 on cruise, `formcp` -0.20..0, `sidecp` -1.4..-0.95. Its header documents four
 prior re-baselines (#1171, #1203, #1204, #1206). Note the `induced > 0.08` floor is over
 *all* rows; only the `< 0.16` ceiling is cruise-filtered.
- `e2e/cases/flight/454-static-margin.txt` — `sm` 0.51..0.59 against the bench's
 `+0.5532`, `aoa` 2.2..2.8, plus the same 568.11 kg cause pin.
- `e2e/cases/flight/492-elevator-trim.txt` — `induced` 0.30..0.52 and 0.30..0.42, `ld`
 **7.7..8.6**, ctrl deflection 11.5..12.5 deg.
- `e2e/cases/flight/485-per-surface-alpha.txt` — asserts the exact ten-part set
 `{wing_l,wing_r,tail_l,tail_r,fin,elev_l,elev_r,rudder,ail_l,ail_r}` and
 `len(surface) == 10 * len(drag)`. Any change to *which* parts the `[surface]` row
 covers reddens this by construction.
- `e2e/cases/flight/1211-held-alpha-polar-of-the-xr2.txt` — `cd` 0.43..0.46, `a`
 4.7..4.9, body bill 2.45..2.65 m2, `profile` 0.37..0.43, `induced` 0.40..0.55,
 `sidecda` 1.28..1.36, `sm` 0.66..0.71, `ld` 1.9..2.4.
- `e2e/cases/flight/1206-xr2-throttle-open-envelope.txt` — mass `4044.24 +/- 1.0`, 27
 parts, `jetA == 0.0` on **every** row, an explicit thrust law recomputed inline
 (`0.5*rho*0.35*(490000 - v^2)` within 3%).
- `e2e/cases/flight/151-chute-terminal.txt` — `a` 3.05..3.20 on hang rows (this is the
 case #1171 broke via a capsule mass halving; see #1205).
- `e2e/cases/flight/947-a-hidden-body-normal-force.txt` — since #1269 the case no
 longer holds a `sidecp` *band*: sign on every billed row (`:89`), a depth count
 (`sum(sidecp < -1.0) >= 20`, `:90`), a floor (`min(sidecp) > -2.6`, `:91`). The
 `-3.6..-1.2` -> `-2.5..-0.7` re-band in `7f656edd` is history, not a live pin — see #1239
 below.
- `e2e/cases/flight/1097-a-wingless-lifting-body.txt` — `bodycda >= 0.05`, `ld <= 1.05`,
 `cd <= 1.0005`: pinned to `liftbody_4m`'s fitted 0.65/1.0/0.1 anchors.
- `e2e/cases/flight/1258`, `flight/1305-b`, `ui/734`, `ui/1207` — silhouette/torque/watt
 figures tied to shipped parts.

## 4. Fragility and health

**#1201** (open, updated 2026-12-01): "Twenty e2e cases fail on master even run one at a
time", grouped as —

- Group 1, autopilot no longer fires a stage (3): `staging-keeps-the-warp`,
 `autopilot-presses-a-drained-stage`, `far-stage-in-vacuum-is-parked-not-cut`.
- Group 2, the aero family (~11 bands): `static-margin`, `skiff-trim-and-weathervane`,
 `skiff-per-surface-alpha`, `elevator-trim`, `surface-prograde`,
 `no-paint-costs-pixels-only`, `chute-terminal`, `earth-jet-bends-ground-speed`,
 `mars-wind-shows-on-the-tape`, `a-hull-on-the-ground-stands-in-a-wind`,
 `hidden-body-normal-force`.
- Group 3, readout digits moved: `recorder-readout-puts-numbers-back`,
 `map-fit-landed-body-floor`, `hull-card-form-row`,
 `approach-ladder-counts-rungs-up-to-its-reach-and-then-says-nothing`.
- Also red and already filed: `runway-brake-at-10x` (#1192), `fuel-link-symmetric`.

Where it stands today: the groups were worked, not swallowed —
`0bda4d9b` (#1201 group 1), `c6b6a84a` "The skiff's aero bands follow its mass, not its
wing (#1201)", `4f10abe5` and `6a344cdc` (group 3). I re-ran five of Group 2 at
`04fdb411`: **5/5 pass** — `static-margin` 2.9 s, `skiff-trim-and-weathervane` 0.8 s,
`elevator-trim` 0.8 s, `hidden-body-normal-force` 2.6 s, `chute-terminal` 16.5 s.
`tmp/e2e/history.csv` records the full 20-case list at `fa5b5bf9` on 2026-12-01 as
**19 passed / 1 failed in 80.1 s** at `--jobs 2`. The issue stays open because the
battery as a whole has never been re-swept.

**#1239** (closed, Topic/Aero) is the instructive one. `flight/947-a`'s `sidecp` band went
red on two rows at the near-zero end. Its body guessed the jet line; the bisect (77
commits, 6 steps, ~40 s per rebuild) landed on `2cf8364f` *"Weigh parts off their own mesh,
not the cylinder around them (#1171)"* — a commit touching **no aero code**, which moved
2,339 kg and therefore the COM the lever is measured from. The second half is worse:
the same ARGS now print 24 billed rows where they printed 53, so the commit message reads *"rather than keeping a band whose far end tests
nothing"*. Closed by re-reading the band with the reason in the file (`7f656edd`); #1269
later replaced the band with the sign-plus-count shape described above.

**#1117** (open) — `ui/734-wing-card-holds-its-numbers` flakes because
`CHECK 2 <= len({distinct "Drag power" labels}) <= 5` (that file, line 37; the AoA twin at
line 38) is physics/timing luck: `--ui-list` stamps are wall ms while the sim advances by
wall clock, so a dump landing on a flat stretch of the wing load yields one distinct label.

**#1142** (open) — the print-quantum pattern, still unfixed: `src/tick.cpp:1515` is
`printf(" Ld=%.2f", ...)` and `src/tick.cpp:1558` is
`printf(" BodyCdA=%+.2f m2 BodyCp=%+.2f m", ...)`. So
`flight/1097-a`'s floor had to drop 0.5 -> 0.05 (that file, line 59-60 admits
"#1142 is open on printing the family at 3 dp so these floors stop being tight"), its
identity pin has to filter rows (`d["ld"] >= 0.2`, line 89), and `max(cd) >= 0.9995`
passes because the printed value rounds to 1.000.

**Systemic:** `.gitea/workflows/lint.yml` (steps `:33-48`: `make test-gen` at 37, the mesh
check at 48) runs one generated-data gate and one advisory mesh step — *"this workflow compiles NOTHING"*. So #838 and #1205 are both still open: a red
aero case is invisible until someone sweeps by hand, and the honest way to re-derive an
aero band (bisect) costs a rebuild per step.

**Pins that are good, and worth copying:** #1201's fixes pinned the *cause* rather than
the effect — `abs(m["mass"] - 568.11) < 1.0` and `m["parts"] == 13` in `490`, and
`flight/490` now counts its own selection first
(`len([d for d in drag if abs(aoa)<=6 and abs(beta)<=1.0]) >= 35`) because `all()` over an
empty selection passes (#653). Almost every aero CHECK needs a `is not None` guard because
`AoA`/`Induced`/`Profile`/`CpL`/`SM`/`SideCdA` dash with the flow (#560).

**Deliberately red:** the `KNOWN-RED #NNN` marker (#1330, `e94b484a`) appears in only
three files — `flight/36-fuel-link-symmetric`,
`flight/1216-b-heavy-hull-sinks-through-its-struts-at-a-20-m-s-arrival`, and
`flight/1262-a-the-same-ground-roll-twice-gives-two-different-runs`. That last one matters
for aero: the repo's own determinism claim is knowingly red, and `RUNS 2`/`RUNS 3`
(`e2e/run.py:168` `RUNS_SKIP_RE` skips only `[perf]`, `bake_ms=`, startup lines) is the
only tool that can even express it.

## 5. Measurement gaps

Things a person cannot currently measure or see:

1. **No per-part force breakdown in flight.** `[surface]` (`src/tick.cpp:1725`, parser
 `e2e/run.py:874`) gives only `a= q= mach= watts=`. The vectors *are* built —
 `Vehicle::lastForceVecs` is pushed at **12** sites — `src/vehicle.cpp:2719, 4173, 5133,
 5348, 5415, 5585, 5628, 5740, 5978`, plus `6336` and `6403` (ground contact) and `6883`
 (RCS) — but they are consumed only by the on-screen arrows
 (`src/gameui.cpp:8020`) and are cleared whenever nothing asks
 (`src/tick.cpp:194-195`). The nearest text dump is `OSP_SHIP_DUMP=1`
 (`src/vehicle.cpp:4905`), which is explicitly *"ONE shot per process, for whichever
 Vehicle reaches the drag pass first, at whatever attitude that happens to be"*, prints
 a per-part row of `m fwd right up projA visA dep cd liftA ctrlA noseDot cpOff (f r u)`
 (`src/vehicle.cpp:5077-5082`) — no forces — and
 `OSP_SHIP_DUMP_BETA` only moves which substep fires. `#1105` (ship-wide-only Side
 columns) is closed; `#1111` (the body-lift arm on a chart HIT untested in the vehicle)
 and `#1110` (three per-part silhouette columns nobody reads) remain open.
2. **No drag polar artifact.** `[drag]` splits `Cd x A`, `Profile=` and `Induced=` but no
 artifact tabulates them against alpha for a *shipped* hull. The aerosweep prints such a
 table for its own 3-part rig and discards it; `aoa_polar.py --csv` gets close but is
 one trim per process, elevator-only, and glides (so Mach walks under the row).
 `res/ships/README.md:196-208` is the recipe, and it is a hand-run incantation.
3. **No `q` on the aero row, and no max-Q.** `[drag]` carries `rho`, `|v|`, `Mach` —
 never `q`. `q` exists as a recorder channel (`src/recorder.h:63-66`, plotted by default
 at `src/recorder.h:359`) and on `[ascent]` (`src/tick.cpp:869`, only while the ascent law runs **and** `--ascent-log` is on:
 law runs). Reconstructing q from a `[drag]` row is a documented trap: #1221 added
 `tas=` precisely because `|v|` is ground speed and the two "differ by more than a factor
 of two in q". Nothing records max-Q; `#554` (no structural limits, no max Q) and `#988`
 (the recorder samples on run time, so at warp the graph can miss a peak) are open.
4. **No wind-tunnel mode.** There is no `--aero-sweep`: you either fly (and alpha is
 whatever the flight visits) or you run the 3-part unit rig. `aoa_polar.py` can only hold
 an angle through authored elevator trim — it refuses any hull with no matching part
 prefix — does one trim per process, cannot command a sideslip, and cannot command a
 bank or a rate.
5. **No A/B of two builds' flight traces.** `#672` is open verbatim: *"a flight recorder
 trace outlives its flight, and nothing can play one back"*. `aoa_polar --parts` A/Bs
 two catalogues inside one binary; `RUNS 2` (`flight/1326-a`) diffs two boots of one
 binary; nothing diffs two binaries. Meanwhile the determinism control
 `flight/1262-a` is `KNOWN-RED`.
6. **Wall clock of an aero regression pass.** Unit side: 66 binaries, `make test` = 19.3 s warm
 warm, the three aero binaries total under 30 ms. e2e side: 5 aero cases = 16.8 s
 (`--jobs 2`), 20 aero-ish cases = 80.1 s (`--jobs 2`, 2026-12-01). The 45 `[drag]`/
 `[surface]`/`[ctrl]` cases are individually 0.8-16.5 s, so an aero pass is on the order
 of **2-4 minutes**, against a full battery of "ten minutes at `--jobs 6`"
 (`e2e/README.md`), measured in `Makefile:966-967` as *286 cases at `--jobs 6` took
 498 s against 2960 s of summed case time*. Add ~30 s of rebuild per attempt (the phony
 `version` target), and the real cost of one aero hypothesis is "a few minutes" — which
 is affordable, except that no command exists that runs *exactly* the aero set.
7. **Nothing connects the catalogue anchors to the flight numbers.** A shipped part's
 `body_lift`/`drag_*` pair is gated by `utils/art/gen_parts.py --check --strict`
 (drift from the generator, not physics) and by two aerosweep sections for two families.
 `#1140` (a mod's part can glide 4.7:1 with no wing), `#1108` (the VAB Aero row cannot
 price hull lift), `#1141` (which silhouette the body-lift kernel should bill) and
 `#1237` (a plane's drag jumps 54% between level and 3 deg because its side is priced
 like its front) are all open and all describe the same missing seam.

# Aero and air: the law this project holds to

Living guidance, not a snapshot — edit it when the law changes. It exists because until now
these rules lived only in gitignored `tmp/aero/work_order.txt`, so a rule that decided an
implementation was ungreppable, unreviewable, and gone after the next `tmp/` clean (#1354).
The work order stays what it is: **the order of work**. This file is **the law**. Where the two
disagree, the code and the tickets win, and this file is wrong until it is fixed.

Deliberate rule for this file: **no measured numbers without the tool that re-derives them.**
Dated figures in prose rot and then get quoted. `res/ships/README.md` is the airframe ledger
and owns design points; `reports/` owns snapshots; here belongs what a change must not break.

## The force pipeline

- Lift is **per part, in the part's own mount frame**, feeling `airRelativeVel + ω × r` and its
  own `q`. `drag.h::localFlow` is the ONE composition of that — nothing else may add the two.
- Slope 6.0/rad, drooping from the stall angle, zero past `2 × stallAngle`; induced drag per
  part on its own aspect ratio. A surface's drag bill has **two halves — form CdA and induced
  CdA**; billing form alone under-reports a lifting airframe at cruise (#730).
- Hull drag is the **union** projected silhouette × an area-weighted mean part cd, applied at
  the silhouette's centre of pressure, feeling the flow *there*. The **arm** comes from each
  part's projected centroid (#512) while the **weighting sums areas** — that gap is #514, and
  it is why hull lift lands where the game's only damping is weakest.
- One attitude frame: `attitudeRef()` (== `rootPart()`). Every law, the stick and every printed
  heading ask it; nothing keeps its own copy of "which way am I pointing".
- `applyAeroForce`'s `rho < constants.h:kRhoFloor` return is the ONLY "there is no air"
  decision, and it sits ahead of the geometry refresh, the AeroFrame, both silhouette loops and
  the surface bill.
- A non-spinning body is bit-identical to the pre-#483 law. That is what makes a law change
  testable by row-diff instead of by vibe — keep it true, or find a new oracle first.

## Mach and the regime join

- ONE `flowMach` read per surface per pass. `liftSlopeMach` feeds lift, authority and rate
  damping, so compressibility is inherited rather than carried three times.
- `waveCd` adds an **absolute cd to the two chordwise anchors only** — never to the broadside or
  the spanwise edge share, because those are not a section meeting the flow chordwise.
- The blunt body's cd reads no Mach: **decided exception** (#635). Do not "fix" it by blending.
- `regimeMix` joins subsonic to supersonic across a band, and an authored `drag_*_sup` of 0
  means **unauthored — inherit the subsonic anchor**, never "no drag at speed" (`shipdef.h`).
- A lifting or steering part may NOT author `*_sup` keys; the loader refuses them, because a
  parsed-and-stored number nothing reads is worse than an error.

## Control surfaces: DEFLECTION ONLY, and they pay

- There is **no alpha term and no surface pitching moment**. Therefore `ALPHA = 0` is the only
  pitch equilibrium for a symmetric part, so a stable airframe needs an **aft download** — i.e.
  tail incidence. On a surface mount, the shipdef/save `"roll"` IS incidence; a 180° twin needs
  the opposite sign.
- Trim = shipdef/save + the part's slider, always inside the part's own travel.
- `load_parts_catalog` (`src/shipdef.cpp`) refuses `lift_area > 0 && control_area > 0`,
  refuses `body_lift` on a surface, and refuses `control_area` without `max_deflection`. Read the loader's refusals before mutating a def to make a test move.

## Hull lift and the pair it must travel with

`body_lift` (`drag.h::bodyLiftCdA`) is a signed anchor billed ⊥ the FLOW at the part's projected
silhouette centroid. Default 0: **no hull lifts until a family opts in WITH re-fitted drag
anchors**, because `drag_side` already bills a crossflow pressure share (`partCd`'s
`drag_side × (1 − c²)` weight) and opting in without re-fitting over-charges pressure. The pair
test (`test_aerosweep.cpp`, `test_the_lifting_body_pair_is_fitted`) enforces both halves.
Note what #1109 found: for a mount-centred part the lever term of the pitching moment is exactly
zero, so the shipped hull slope says nothing about **static margin** — an opt-in that only
re-fits drag has not established that the airframe still returns to trim.

## Authority, wheels, RCS: how a control budget is spelled

- Wheels are **rows**, one per drum (its axis, its rated N·m). `wheelRatingSum()` is a BUILD
  fact, never a budget (#648).
- RCS bells are their own rows priced by ARM, solved **last** over rows **disjoint** from
  wheels/plates/TVC, reaching the hull as force at the pod — never `ApplyTorque`.
- Authority rows are `InlineVec` and rebuilt per substep: the law, not an optimisation target.
  `actuators.h` takes them as container templates so they cannot re-enter the heap (#645 must
  not undo that).
- A surface at its travel stop has no room left for trim; a hinge rate limit is real travel, not
  a cosmetic delay (`drag.h::hingeSlew`).

## Air columns

- Two families: one exponential (`sea_level_pressure` + `scale_height` + `composition`), or a
  `layers` table plus an authored `height`. A layer table **must** author `height` and **must
  not** author `scale_height` — `src/system.cpp` refuses either way beside the layer-table resolution, and a
  negative `scale_height` beside a table is a dead number, not "no scale height".
- Unknown atmosphere keys **refuse** now (#721): the key list is `kAtmoKeys` (`src/system.cpp`)
  and a typo names the body, the key path and the keys that ARE read.
- THE TRIO LOCK: `p0 = rho0 · g · H`, `a = sqrt(gamma · g · H)`, `T0 = g · H · M / R` — a
  property of the column, not of the spelling. The FILE authors `sea_level_pressure`; the loader
  resolves `rho0` from it, and on an exponential the gas **cancels**. Direction matters: with
  `rho0` authored instead, warming the datum *raises* sea-level pressure, i.e. invents weight.
- `H == Rs·T/g` may NEVER be an assertion, ours or a source's (#685) — the number silently
  sacrificed is always `T`. Inside a level, `H_rho = T / (g/Rs + lapse)` (#686), so a table buys
  *shape*, never warm-and-thin. The column is weighed in geopotential depth
  (`g·R²/(R+z)²`) at `seaLevelRadius`.
- `rho/T/p/a` are FLAT at or below the datum and a hard ZERO at or above `height`.
  `top()` = authored height else 10·H. Not just air: `shellEdge = max(kMinShell, 1.2 × top)`, so
  a top moves the rot frame, the LowOrbit band, the HighOrbit cut, spawn beds and the atlas disc
  together. A thin air is structurally free — the 100 km floor swallows it.
- THE BAND (#682): a top is defensible only if a circular orbit just below it feels
  10…1000 Pa of `q`. `utils/check_atmo_band.py` weighs every shipped column on `make test`;
  waivers are bound to a value, so moving a ceiling refutes the waiver by name.
- Composition is authored by **mole** fraction; `molar_mass` and `gamma` are refused keys and
  resolved. The jet gate bills a **mass** fraction against the engine's rated intake, halves
  combining by min.

## Wind

`airRelativeVel = v_ship − (co-rotation + windAt)`, read in ONE call, in the equirect
east/north basis. Rows are `{alt, east, north}` m/s **relative to the ground** (the spin carries
the ground), alt off the datum, linear between rows, HELD past the last. The loader refuses
unknown keys, non-rising alt, `|v| > 500`, more than 64 rows, and rows above `top()`. It is
**subtracted**. Horizontal rows move Beta, never the spawn-line AoA canary.

## Readouts

Off a **direction** → dash. Summed off **forces** or solved from the **body** → print. A
**magnitude of the flow** → print. Absence means *no source* and reads as a dash, and an absence
needs its own spelling no authored value can collide with (#726) — never a plausible 0. Cadence
and readout state live on the object that OWNS the window, not in a static in the drawing loop,
and a rails reset takes a readout's value, peak and gate together.

Two questions close every piece of this work: **can this readout ever be non-zero?** and **which
mutation makes this test red?** If the answer to either is no, it is not a readout and not a
test.

## Decisions not to relitigate

- Kerbin is Earth-like: 288.15 K dry air, `rho0` 1.225, seven US76 levels, top 85 km (#686/#690).
  Shay and Laythe ride that answer.
- **No VAB gating** for new airplane parts.
- Authoring licence: this is not a replica and not a climate model. Inventing a value is fine
  **when it is written down with its analogy and its consequence**. Reusing a published row that
  contradicts our own light is not inventing — it is inheriting someone else's inconsistency.
- Climate, humidity, rain, clouds-as-physics: disclaimed, out loud, forever.
- **The game has no failure mechanic**: `PartDef` has no thermal or structural fields, and the
  only part that ever leaves a ship is a decoupler the player pressed. So heat would be the
  game's FIRST way to lose something, which is why readouts come before damage.
- HEAT FAIRNESS LAW: heat may only end a mission at a moment the PLAYER authored — the interface
  aimed at, the throttle held, the parts mounted — never silently through a coast they did not
  choose. No hidden red bar.
- RAILS REFUSE THE AIR (`constants.h`, `game.cpp`): a rails ship is vacuum by construction, so
  an aero load needs no fudge at warp. Rails do NOT refuse the ENGINE, so an engine's number has
  to behave at warp.

## Where the rest of it lives

- Order of work, and the dated measurements behind the figures above: `tmp/aero/work_order.txt`
  (gitignored).
- The aero programme's staged plan, regime by regime: `reports/aerodynamics-roadmap2026_12_02/`.
- Per-airframe design points and their measured L/D: `res/ships/README.md`.
- Re-derive rather than quote: `utils/atmo_profile.py`, `utils/check_atmo_band.py` (runs on
  `make test`), `utils/make_solar_system.py --check`, `utils/gen_systems.py --check`,
  `utils/art/gen_parts.py --check --strict`, `make aero-faceprobe`, and `./osp` with
  `--info-log`, `--solar-log`, `--atlas-dump MS`, `--ascent-log`, `--drag-log`.

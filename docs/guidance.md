# Ascent guidance: the law, the driver, and what v1 does not do

Reference for agents getting oriented in the ascent autopilot. Like
docs/terrain.md and docs/aero.md, this is a map of what the code does TODAY,
not a spec: dated decisions live here with their reasons, and a law that
changes must change its sentence here in the same commit. Tuning constants
quoted below are snapshots from src/guidance.cpp's tuning block — every one
is what tests/test_guidance.cpp's closed loop settled on, and the header says
so in the code; re-derive them rather than trusting the text.

Companion docs: docs/save.md §3 owns the `ascent_ask` row (the ask travels
across worlds and into new careers); docs/staging.md owns `stageIsDue`/
`canBurn` as hull questions. This doc owns the mission: what the law computes,
what the driver sends, and the refusals.

## 1 · Where everything lives

| Piece | Where | Notes |
|---|---|---|
| The pure law | `src/guidance.h` | `AscentLaw`, `AscentTarget`, `AscentAsk`, `AirFacts`, `GuidanceState`, `AscentCommand`, the phase enum. No Vehicle, no frame: a test feeds it a synthetic trajectory. |
| The driver | `src/guidance.cpp` | `flyAscent`, `airAboveHull`, `releaseAscent`; the frame dance and the Command mapping (#424). |
| The window | `src/gameui.cpp` | the Guidance window: the player's fields (#612), the Go/Cancel doors. |
| The ask's save row | docs/save.md §3 | `ascent_ask`; written only when it differs from the default (#612 stage 2). |
| CLI | `src/cli.cpp` | `--ascent` arms a mission on a boot ship (help reworded in b9fe3912, #960). |
| Conics | `src/orbit.h` | `computeOrbitElements`, `apoapsisAsl`/`periapsisAsl` — the law's eyes. |
| Hull answers | `src/vehicle.h`, `src/staging.cpp` | `canBurn()` (#607), `availableAccel()`, `stagesLeft()`, `stageIsDue()` (#928), `Command` (#424). |
| Unit test | `tests/test_guidance.cpp` | the closed loop that priced the tuning; pins the airless shape. |
| e2e | `flight/610`, `flight/616`, `flight/894` | 100 km on an airless body; switching parks the mission; a railed hull dashes its apsides. |

The split is on purpose (guidance.h's header): `AscentLaw` is PURE — state and
capability in, aim and throttle out — and `flyAscent` is the driver that
converts frames once per tick and sends the result through `Vehicle::Command`.
Everything the law computes lives in the body's NON-ROTATING frame: in a
rotating surface frame `GetVel()` is ground-relative velocity, which on a ship
crawling off a pad points nowhere near its orbit's prograde. The law never
sees a frame.

## 2 · The ask and the law are different objects (#612)

`AscentAsk` is what the player types into the window; it OUTLIVES a mission —
the loop is read the readout, tweak a field, re-fly — and it is saved.
`AscentTarget` is what a law is armed with; it is thrown away and rebuilt from
the ask, phase machine and all. Two laws keep them honest:

- **Altitudes are metres above sea level** — the datum, what the navball reads —
  not radii (#404). `peri_asl` is the FLOOR, `apo_asl` the CEILING; a swapped
  pair has no stopping point, so the ctor asserts `peri <= apo` and the window
  refuses the pair at the field.
- **Whether a plane was ASKED is its own flag** (`ask_inc`), not a magic
  number: an inclination is 0..180 deg, so no value is free to mean "none" —
  reading a negative field as the law's sentinel made a due-equator ask
  unsayable (#610 review). The law's sentinel stays -1; `target()` translates.
- `operator==` is defaulted: "did the player touch these fields" is one
  comparison, which is also the save's write gate.

## 3 · The air a mission starts inside (#960, #961, #962)

`AirFacts {overhead, column}` is settled ONCE at arm time by `airAboveHull()`
and held by the law for the whole flight — nothing in the flight changes it, so
`step()` never re-reads it. Both numbers count UP from the launch point: air
above THIS hull, not the body's whole column.

- **Height half**: `airOverhead(air_top, launch_alt, ...)` — air top minus where
  the launch began; born at or above the sky, nothing overhead. The profile is
  flat below the datum (#245).
- **Weight half**: the profile's own pressure at the hull, divided by
  `airGravity()` — the hydrostatic reading `dragAtm()` weighs air with (#697,
  #739), so the law cannot size its turn from a different figure than the
  flight is billed with. `physical()` is this repo's one answer to "is there
  air here?", so the law cannot disagree with the aero pass.
- **Read at the hull's COM, not the pad's plaque** (#850/#977): a building
  bubble's origin is the building, so a deck inside its own sky is sized from
  the air overhead, and a hull that starts above all of Kerbin's air is not
  credited with all of it.
- **Guards fail CLOSED** on `!(x > 0.0)`: NaN answers "no air" (angmath.h's
  law), and the ctor asserts the held facts finite and non-negative — a NaN
  column would buy the FULL Kerbin bend (#960 review).
- `kAirColumnFull` (1e4 kg/m²) is where a sky counts fully in the schedule;
  the shipped bodies leave a wide gap around it and Kerbin sits ~3% over its own
  column — the threshold's placement in that band is untested and **#978 owns
  the decision**.

A flight crossing an SOI keeps the LAUNCH body's air while mu/sea_r follow the
new parent: the v1 assumption is that the schedule was sized for the pad it
started at.

## 4 · The phase machine

`Pad → Ascent → Coast → Circ → Done`, with `Failed` beside them all.

- **Pad → Ascent** the first tick not grounded. One-way: a hull that comes back
  down is not a mission still flying — `Failed` with "the ship came back down"
  outranks the dry-tanks verdict (#931), because the old order printed the
  consequence, not the cause.
- **Ascent → Coast** when apoapsis reaches the ask: that is the transfer, and
  the rest of the mission is one burn at its far end.
- **Coast → Circ** by a lead sized from the burn, never from the clock: half of
  the burn's own length (`kLeadFrac` 0.5), because the node is where dv is
  cheapest and a non-impulsive burn strays from it. At low asks the dv is big
  and the burn is long; a constant lead or a `2*dt` floor changes no flown case
  (#610 review). The node is CAPTURED (`circ_node_r_`) when the burn starts:
  gating the cutoff on the live apoapsis — which this very burn is raising —
  stops early (the old prototype answered a 50 km ask with 16.9 x 50.1 km).
- **Circ ends** when periapsis catches `min(captured node, sea_r + peri_ask)`:
  periapsis cannot be lifted past the apoapsis it is matched to without
  over-circularising somewhere else. Then the SHAPE test decides the verdict:
  Done only if periapsis is at the ask AND apoapsis is inside the band, else
  Failed — "this profile overshoots at this altitude". Claiming an orbit nobody
  asked for is worse than admitting the profile missed it.
- **Done is a pair of apsides, never a speed**: periapsis at the ask (the floor)
  and apoapsis within `shape_band = max(3 km, 6% of apo)` above it (the
  ceiling). Periapsis alone would call a 20 x 300 km answer to an 80 x 200 km
  ask a success. The band is the finite-burn overshoot (~4%), not a fudge;
  #611 owns the wider question.
- **Failed, the whole ladder**: no usable conic; the ship came back down (#931);
  the tanks are dry — and the verdict NAMES a refused press beside it (#941):
  "and a stage press was refused (crew aboard / root seam)"; no thrust
  available; or a grounded stage whose thrust is below its own weight (#615) —
  the third way a stage cannot fly, undiscoverable downstream because the phase
  machine waits for an apoapsis a TWR<1 hull never builds.
- **Rails**: a railed hull gets "ship is on rails: no commands sent" and no
  commands — armed thrust on a railed ship is a silent no-op (tick.cpp skips
  railed ships in the force loop), and e2e flight/894 pins that the apsides
  dash while it is.

## 5 · The aim: a pitch schedule over the high-water climb

`pathAngle(climb, ask, air) = atan2(h_half, climb)` — 90 deg off the pad,
-> 0 as we climb, where `h_half = max(1000, max(kFlatHalf*ask, kFlatAir*weight*min(overhead, ask)))`:

- `kFlatHalf` (0.03 of the ask): airless, flat EARLY and LOW is what buys
  apoapsis cheaply.
- `kFlatAir` (0.40 of the air OVERHEAD, weighted by the column): inside air,
  drag bills `(CdA/m) * integral(1/2 rho v ds)` — the PATH flown through dense
  air times how fast — so a hull that only balances drag at speed must climb
  out first and lean over after. The air term only ever DELAYS the flatten, and
  it is capped by the ask (a turn that outlasts the ask has no stopping point)
  and stays under 1 so the turn ends INSIDE the sky it was sized from: at and
  above the air top lastDynPressure is exactly 0 (#960, #962).
- **The climb is the high-water mark since the launch, not the live height and
  not the datum** (#930, #979, #982): a schedule over a coordinate is two-way
  in time, so a hull dragged back down would be told to point up harder and
  sink for ever; and a mission born inside its own sky would start kilometres
  INTO its turn. `launch_alt_` is written ONCE on the schedule's first tick —
  a hull on the ground there takes its own height (a 56 km deck would otherwise
  sit 56 km into its own turn), a hull already flying reads from the datum
  (#982). Its -1 is a marker, never a tested sentinel.
- The horizontal the turn aims along: the ship's real horizontal velocity once
  it is moving downrange past 20 m/s (keeps the turn in the conic's plane),
  the launch heading before that. The launch heading is worked out ONCE from
  the pad's own geometry: `sin(az) = cos(i)/cos(lat)` from the pole-line basis
  (Frame::spinAxisRelTo — the POLE, not omega(), which is zero for a body that
  does not spin and left the heading radial for the whole flight, #610 review).
  Pole and unreachable-inclination sites say so in `why_` instead of pretending.

## 6 · The throttle: energy by lever, direction by aim

`speedCap(mu, r, ask_r) = sqrt(mu * (2/r - 2/(r + r_ask)))` — the fastest the
ship may go here and still have its apoapsis at the ask. The throttle closes
on it through a proportional band `0.1*v_cap + 20` m/s, clamped 0.05..1 while
burning. This is not decoration on this game's stages: an over-throttled ship
spends the mission's delta-v in its first minutes, so the law steers ENERGY
with the lever and DIRECTION with the aim, and following the cap IS the
transfer. While a throttle key is held the PLAYER owns the lever (#400) and
the law takes it back the tick the key is up.

## 7 · Staging: an ask, never a press (#928, #941)

`want_stage` is NOT a Command — a press restructures the vehicle list, so the
caller acts on it before the substeps (Game::stageVehicle). The law's policy:

- Press when the stage is DUE (`Vehicle::stageIsDue()` — the VAB's own question
  on live tanks, staging.cpp draws the same answer) or has RUN DRY while
  presses remain. One ask per value of `stages_left` (`stage_asked_at_`), so a
  press does not fire every tick.
- `has_propellant` comes from `canBurn()` — per IGNITED engine, over the
  resources THAT engine draws and the fuel groups it can reach (#607):
  `availableAccel()` never reads the tanks and reads healthy at zero fuel.
- **A refusal is the case the counter cannot see** — `stages_left` stays put —
  so the caller answers back through `pressRefused()`. Crew refusals are
  fixable mid-flight (EVA the kerbal): the latch releases and the ask is
  throttled to one line a second (`kPressRetryTicks` 60) until fixed. Root is
  decided in the VAB: remembered for the verdict, never re-asked. A stage that
  runs dry while the door is shut still ends the mission — a law that waits on
  a player flies unscoreable missions.
- `NothingSeparated` is NOT a refusal: it steps `stages_left`, the ordinary
  feedback, and clears any remembered refusal.

## 8 · The driver's command mapping (#424)

`flyAscent(v, law, dt, *want_stage)` runs once per logic tick, AFTER key input
(the law sees this tick's throttle keys) and BEFORE the physics substeps:

- **Sas/SlewFree is a latch and Command's Sas case TOGGLES**: send only while
  not already latched, and release it on the first tick the law decides not to
  fly — else the ship steers on after the law is gone, and a latched slew keeps
  it off rails. `releaseAscent` is idempotent for exactly this reason.
- **Aim is a per-tick setpoint**, restated every tick, back in the hull's basis
  (`transpose(GetOrientRelTo)`), the same way `slewTargetDir` speaks.
- **NaN aim refuses the whole tick** (#609): ShipCmd(Aim) would leave the hull
  holding its last good setpoint. **Zero aim is a different answer** — Done and
  Failed ticks return it — and it cancels the aim ONLY: an early return there
  left the throttle lever wherever the circ burn had parked it.
- **Thrust is armed THIS tick only** (tick.cpp clears it); **ThrottleSet is the
  lever, which latches** — zeroed on coast ticks, else a stale full lever burns
  through the coast.
- The press ask is reported BEFORE the bail-out ticks, because the law has
  already spent its latch: swallowing it here strands the stage for the rest
  of the mission.
- One law per hull, one hull per law: a second mission fights the first for the
  aim and lever channels (the window refuses a second Go, #612).
  `Game::ascent_ship` is the gate; switching away parks the mission and
  releases the hold (e2e flight/616).

## 9 · What v1 does NOT do (guidance.h's own list)

No drag closure (the air reaches the law only as AirFacts — no q, no
flight-path closure), no descent or landing (a hull back at the ground FAILS,
#931), no transfers, no plane change after launch (inclination comes from the
launch heading, not steered), no mid-course re-burn (a missed circularisation
cutoff reports Done/Failed, not retried). Staging is an ASK only (#928): the
law does not resequence the plan, choose drops for performance, or know what
the press did.

## 10 · Asserts — the invariants the code trusts

- ctor: `peri_asl <= apo_asl`; air facts finite and >= 0 (NaN would buy the
  full bend, and min/max swallow it).
- `step`: `sea_r >= 0` (a datum below the centre makes altitudes lie);
  `launch_h_` finite and horizontal once set (a bad heading is not a local
  bug: a non-horizontal one climbs for ever, a NaN one poisons every command).
- Circ sizing: `can_thrust` (the branch above tests it).
- Driver: `!c.burn || aimed` — burning along no direction is a contradiction.

## 11 · Re-derive, do not quote

- **Unit**: `tests/test_guidance.cpp` is the closed loop that priced the
  tuning; the airless shape is pinned there.
- **e2e**: `python3 e2e/run.py flight/610 flight/894` — 610 flies a pad ship
  into a circular 100 km on an airless body; 894 pins that a railed hull's
  apsides read None; 616 pins the park/resume on ship switch.
- **Manual**: `--ascent` arms a mission on a boot ship (the help text describes
  the actual air model after b9fe3912, #960); watch the window's readout,
  which quotes the law's own `airFacts()` so readout and schedule cannot
  disagree about the sky.
- **History**: `git log --oneline -- src/guidance.cpp src/guidance.h` is the
  dated-decisions quarry; `git log -S'pathAngle'` for the schedule's entry.

## 12 · Dated decisions

Harvested from the real history; SHAs are commit abbreviations, dates are
author dates. Revocable on purpose — disagree with the reason, not with the file.

- `bab12ae9` 2026-11-05 — a stage that cannot burn says so beside its rating
  (#607 part 2): the potential never reads the tanks.
- `541a3036` 2026-11-10 — the law refuses a stage that cannot lift off (#615):
  TWR<1 on the pad is undiscoverable downstream.
- `d6987fa8` 2026-11-16 — the mission stops for a hull that lands and keeps
  its nose up (#930, #931): the high-water ratchet and the grounded verdict.
- `ddc2248a` 2026-11-16 — the autopilot presses the stage the VAB says is due
  (#928): two facts from the hull, an ask not a press.
- `d2429a26` 2026-11-17 — a refused stage press is retried and NAMED in the
  verdict (#941): Crew fixable, Root remembered.
- `81998cfe` + `814d73df` + `e3338e62` 2026-11-17 — the pitch schedule keys on
  the air, not just the ask (#960); a thin sky buys no trajectory; the air is
  weighed in one gravity (#697).
- `d7f4259f` + `b0c78c04` 2026-11-18 — the autopilot's air is the air ABOVE the
  hull, settled at arm time (#961, #962): honest numbers, NaN pins.
- `f0c3b449` + `dead5941` 2026-11-18 — the turn measures from the launch, not
  the datum (#979), and a mid-flight arm is not a launch (#982).

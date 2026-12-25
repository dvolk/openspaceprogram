# E2E index

Generated from each case's `CLAIM` and `KIND` by `python3 e2e/index.py`.
Read this before the case files: a case pins the thing in its claim, and
kind says how much weight the assertions carry. Every case flies the e2e
world (`e2e/fixtures/world`), uniformly (#1542); content correctness is
`make test`'s job (the generators' --check plus the C++ loader tests).

| kind | meaning | cases |
|---|---|---|
| `invariant` | a behaviour or a player route the game must keep | 658 |
| `golden` | tuned numbers or a content table -- update deliberately when tuning | 93 |
| `harness` | CLI/test-engine plumbing, not game spec | 27 |
| `canary` | only proves the thing boots | 4 |
| | **total** | **782** |

The whole battery runs: `python3 e2e/run.py` with no selectors, or
`make e2e-all` -- which is what `make release` runs. Nothing caps or
paces a run: how much e2e a change deserves is the caller's
judgement. Select by number, name or path, e.g.
`python3 e2e/run.py save/172 262`.

## known-red (7)

These cases assert by FAILING: each is the end of a curve its
ticket has not reached, and `KNOWN-RED #NNN` keeps the red out of
`make e2e-all`'s failure count while the ticket stays open. One
going GREEN reddens the run with `KNOWN-RED STALE`, because a
witness that stopped witnessing asserts nothing.

| case | witness for | pins |
|---|---|---|
| `flight/1216-a-heavy-hull-caught-by-its-struts-at-a-12-m-s-sink.txt` | #1522 | Dead bed (#1522): no scripted hold reaches the 12.5 m/s arrival since the runway grew, so this red witnesses the missing arrival bed, not the springs that used to hold it. |
| `flight/1216-b-heavy-hull-sinks-through-its-struts-at-a-20-m-s-arrival.txt` | #1522 | Dead bed (#1522): no scripted hold reaches the 20.8 m/s arrival since the runway grew, so this red witnesses the missing arrival bed, not #1216’s struts. |
| `flight/1262-a-the-same-ground-roll-twice-gives-two-different-runs.txt` | #1262 | Two boots of one ground-roll command must answer the same rows. On the shipped async ground they still disagree from t=0.1-6.6 s -- 607 to 1,170 of 31,014 compared lines per pair, every one of them a [terrain] row, because how far the async worker reached at a sim instant is still a function of the machine -- so this case asserts by failing until #1262's decision lands, even though every physics row now matches. |
| `flight/1268-a-a-gentle-looking-catch-is-solid-on-its-bump-stop-for-six-substeps.txt` | #1522 | Dead bed (#1522): this per-substep read of 1216-a’s gentle catch quotes a flight the grown runway cannot fly, so its red witnesses the missing arrival bed. |
| `flight/1268-b-the-drawn-wheel-goes-through-the-runway-at-a-20-m-s-arrival.txt` | #1522 | Dead bed (#1522): this per-substep read of the 20.8 m/s arrival quotes a flight the grown runway cannot fly, so its red witnesses the missing arrival bed. |
| `flight/1380-a-stacking-two-shipped-hulls-diverges-at-level-flight.txt` | #1380 | --aero-sweep over res/ships/two_hulls.json -- liftbody_4m with liftbody_2m below it, 196 kg -- bills the hull-lift kernel's shape (no force to arithmetic dust at alpha 0, all of its slope there), a near-antisymmetric 2 kN m form-drag couple at +-30 deg, and a static margin of -0.183 m at level flight, which is the fix criterion and reads RED until the geometry changes. |
| `flight/1496-a-banked-deck-edge-is-a-ramp-not-a-kerb.txt` | #1535 | Dead bed (#1535): from the #1533 tenth-along spawn the deck edge is a 1.6 m kerb, so this red witnesses the near-end bank, not the mid-deck ramp #1496 graded. |

## flight (319)

| case | kind | pins |
|---|---|---|
| `flight/02-staging-basic.txt` | invariant | Staging drops the spent stage into a ship of its own, taking its mass with it and leaving the rest flying under the next one. |
| `flight/03-thrust-ascent.txt` | invariant | A full-throttle ascent gains altitude and speed while the engine burns. |
| `flight/04-orbit-burn.txt` | invariant | A prograde burn raises the apoapsis and turns a coast into an orbit. |
| `flight/05-rails-warp.txt` | invariant | Rails warp parks a hull on rails around Kerbin and lets it leave again, and the time-accel toast names the rails mode on the way in. |
| `flight/06-ship-switch.txt` | invariant | F6 cycles the fleet and hands the camera and HUD to the next vessel, recentring a panned aim for the new subject. |
| `flight/07-spin-regression.txt` | invariant | Radial-test stacks hold attitude with no phantom spin and no NaN. |
| `flight/08-mouse-orbit.txt` | invariant | RMB drag orbits the camera by exactly yaw -dx/200 and pitch +dy/200. |
| `flight/16-transfer-body.txt` | invariant | A body-transfer plan reports a departure burn that reaches the target SOI. |
| `flight/17-transfer-ship.txt` | invariant | A near-co-orbital rendezvous is a nudge, not a launch-class burn. |
| `flight/18-soi-warp.txt` | invariant | Rails warp crosses an SOI boundary and hands the ship to the new body at 1x. |
| `flight/19-exhaust-scale.txt` | golden | The exhaust plume follows throttle and engine scale within its clamp. |
| `flight/20-porkchop.txt` | invariant | The porkchop window creates and re-uploads its heatmap with no GL error. |
| `flight/22-attitude-physics.txt` | invariant | Rigid-body attitude answers the wheel and COM torques the physics asks for. |
| `flight/36-fuel-link-symmetric.txt` | golden | A symmetric fuel link drains both tanks at the same rate. |
| `flight/37-asparagus-drain.txt` | golden | Asparagus staging drains the outer tanks first and drops them in order. |
| `flight/38-asparagus-flight.txt` | golden | The full asparagus ascent stages five times with the expected thrust and drain rates. |
| `flight/39-prox-fly.txt` | invariant | Proximity checks report the right state for a ship flying near another. |
| `flight/40-prox-ground.txt` | invariant | Proximity checks report ground contact for a landed ship. |
| `flight/41-rebind.txt` | invariant | A rebound thrust key burns and the key it replaced no longer does. |
| `flight/42-thrust-latch.txt` | invariant | A thrust latch stays on after the key is released and clears on its own key. |
| `flight/43-ship-rcs.txt` | invariant | Ship RCS translates the vessel and changes its orbital energy. |
| `flight/44-ship-rcs-fuel.txt` | golden | RCS translation burns monopropellant at the expected rate. |
| `flight/45-dock.txt` | invariant | Two ports in range mate into one vessel and the absorbed hull leaves the world once. |
| `flight/46-undock.txt` | invariant | Undock splits the vessel in two and restores both as flyable ships. |
| `flight/47-dock-approach.txt` | invariant | A closing rate inside the pair's own gate mates it, and the weld leaves no air and no kink at the seam. |
| `flight/48-com-torque.txt` | invariant | Thrust through the COM produces no spurious torque. |
| `flight/49-drag-ascent.txt` | invariant | Drag reduces ascent acceleration and the drag log reports finite forces. |
| `flight/50-cam-shake.txt` | invariant | Camera shake tracks thrust, rises while burning and decays to zero. |
| `flight/79-dock-save-load.txt` | invariant | A docked pair survives save/load as one vessel. |
| `flight/95-tvc-vacuum.txt` | invariant | A wheel-less ship steers in vacuum by gimballed thrust alone. |
| `flight/96-tvc-slew-prograde.txt` | invariant | The autopilot flies a wheel-less ship on gimballed thrust: a prograde hold chases back a stick disturbance. |
| `flight/97-nuclear-engine.txt` | golden | A nuclear engine produces its rated thrust and hydrogen rate. |
| `flight/98-atmo-top.txt` | invariant | Above the atmosphere's top boundary density and drag are exactly zero. |
| `flight/99-rails-airless-arc.txt` | invariant | Rails warp accepts a suborbital arc on an airless body and parks it at the ground. |
| `flight/100-warp-ladder.txt` | invariant | Warp steps up and back down the ladder and reports each rate. |
| `flight/101-recover-ship.txt` | invariant | Recover retires the flown vessel exactly once and leaves an empty world. |
| `flight/102-recover-esc-multi.txt` | invariant | ESC after a recovery returns to the hub with the fleet intact. |
| `flight/103-flight-events.txt` | invariant | Flight events (liftoff, staging, atmosphere) are logged once, in order. |
| `flight/106-recover-refused.txt` | invariant | Recover refuses a flying ship, and the button is what is clicked. |
| `flight/107-recover-grounded.txt` | invariant | Recover succeeds for a ship grounded on its home body. |
| `flight/108-recover-wrong-body.txt` | invariant | Recover refuses a ship grounded on someone else's body. |
| `flight/109-tvc-feel-top-engine.txt` | invariant | An engine ABOVE the COM still steers the nose the same way: the mixer flips its deflection so the torque adds. |
| `flight/110-rcs-box-pair.txt` | invariant | A symmetric pair of 5-direction RCS boxes translates the ship WITHOUT spinning it. |
| `flight/111-rcs-box-one-spin.txt` | invariant | A single off-center RCS box translates AND spins the ship: force at the pod, not the COM (#428). |
| `flight/150-chute-deploy.txt` | invariant | A chute arms and deploys only when its deploy condition is met. |
| `flight/151-chute-terminal.txt` | golden | A deployed chute reaches chute terminal velocity, not hull terminal. |
| `flight/152-chute-flip.txt` | golden | A chute below the COM weathervanes the ship nose-down; one above hangs it nose-up. |
| `flight/160-pad-rest-settle.txt` | golden | A pad ship settles within its first third of a second instead of falling off its spawn. |
| `flight/176-mouse-drag-camera.txt` | invariant | A zero-length RMB press must not open a part window and truncate the next drag. |
| `flight/193-porkchop-range.txt` | golden | The porkchop sliders scale their range with the target's own period. |
| `flight/245-air-below-datum.txt` | invariant | At or below a body's sea-level datum the air is its sea-level density, flat: a hull under the datum gets rho0, its drag, its lift and its jet thrust. |
| `flight/255-tof-past-the-slider-band.txt` | golden | The ToF slider accepts a value past its old hard-coded band and the plan uses it. |
| `flight/309-rails-atmosphere-refused.txt` | invariant | Rails warp refuses a ship flying in air: the gate is the air, not periapsis. |
| `flight/310-rails-atmosphere-drop.txt` | invariant | Rails warp drops to 1x when a coasting conic reaches the atmosphere. |
| `flight/311-rails-departure-periapsis.txt` | invariant | Rails warp allows a high receding burn whose periapsis is under the ground. |
| `flight/312-soi-warp-max.txt` | invariant | Warp to the system's maximum still crosses an SOI and drops to 1x. |
| `flight/356-prograde-dv-budget.txt` | invariant | A prograde burn delivers the delta-v its propellant cost, as speed and as orbital energy. |
| `flight/357-retrograde-burn-costs-energy.txt` | invariant | A settled retrograde burn spends the same delta-v and takes orbital energy away. |
| `flight/358-coast-conserves-orbit.txt` | invariant | A ship coasting in vacuum keeps its orbital energy and angular momentum. |
| `flight/374-mass-log-while-paused.txt` | invariant | A periodic log can be read from a paused, just-loaded world. |
| `flight/375-spin-log-railed-hull.txt` | invariant | --spin-log withholds hull kinematics for a ship outside the physics world. |
| `flight/376-drain-rate-short-burn.txt` | golden | A burn shorter than the gap between --drain-log rows still reports its true kg/s. |
| `flight/376-drain-rate-warp-invariant.txt` | golden | --drain-log's kg/s figures do not depend on the warp factor, and consecutive rows account for all the sim time between them. |
| `flight/376-drain-window-survives-a-ship-switch.txt` | golden | Switching ships does not stretch a --drain-log row's interval or corrupt its kg/s. |
| `flight/377-power-log-balances-the-battery.txt` | golden | --power-log's charge moves at the rate its own printed watts imply. |
| `flight/395-angles-dash-above-the-air.txt` | invariant | Every column the SURFACE window reads off the air dashes together where the hull has no air to read it from -- the angle of attack, the sideslip, the air-relative prograde, the air-relative speed, the stability pair and the wind -- on a body whose air and wind are fully authored, so a dash means "no flow HERE" and not "this body has no wind". |
| `flight/395-beta-dashes-only-up-the-mast.txt` | invariant | [surfinfo] dashes beta= while the flow lies within the ill-conditioned cone of the hull's up axis, with aoa= and aprg= still reporting ~90 deg in 95 m/s of air, and answers a small sideslip once the hull falls out of the cone. |
| `flight/395-surface-aoa-readout.txt` | invariant | [surfinfo] reports the aero angle of attack, the sideslip and the air-relative prograde while the ship has air-relative flow and "-" when it has none. On a windy pad the numbers it reports are the wind's own vector: broadside at rest, tas the ground speed with the air's motion added, and upwind once the tall hull turns into that wind -- the sideslip decaying to nothing as it does. Its stability pair reports a zero slope without inventing a neutral-looking margin for an airframe that has nothing lifting. |
| `flight/412-sea-level-datum.txt` | invariant | A body's authored sea_level is part of its altitude datum: the centre-relative keys carry it and the above-sea-level keys do not. |
| `flight/421-pilot-loses-to-sas.txt` | invariant | With --sas-policy keep, the same held pitch key against a latched prograde hold moves the nose by nothing at all: the law keeps its full demand and out-shouts the pilot on the steered axis. |
| `flight/421-pilot-owns-the-axis.txt` | invariant | With the default pilot-vs-SAS policy, a held pitch key takes its own axis away from a latched prograde hold: the nose swings away while the key is down and SAS closes the error again when it comes up. |
| `flight/426-fin-ring-mixes-axes.txt` | invariant | A cruciform ring of ELEVATORS yaws a hull that owns no yaw-rigged surface: one demanded torque reaches whichever plates lever part of it, while the roll key -- which no plate in that ring levers at all -- still only gets the pod's drum. |
| `flight/448-drag-log-lift-readings.txt` | harness | The --drag-log's signed lift and attitude readings parse in flight and stay inside their bounds. |
| `flight/451-flying-slow-starts-in-air.txt` | golden | The flying-slow bed starts wings-level with its nose along the air at a fraction of the AIR-relative circular speed, so a plane enters its altitude band moving rather than dropping. |
| `flight/454-static-margin.txt` | invariant | The VAB's static margin and the flight log's SM are the same number: a hands-off skiff with 0.55 m of margin flies at +2.4..+2.6 deg of angle of attack and stays wings-level through a 15 s glide (8498 m down to 8267 m). |
| `flight/461-pad-def-attitude-starts-level.txt` | invariant | A ship def can ask for its pad attitude, so a winged airframe starts with its nose on the horizon and its wings level instead of standing on its tail. |
| `flight/472-scripted-cadence-across-a-load.txt` | invariant | A scripted run keeps printing its logs at an exact cadence through a quickload that rewinds the sim clock, and keeps printing them after it. |
| `flight/472-scripted-paused-sim-says-so.txt` | harness | A scripted run whose sim never advances prints the rows AND says the run measured nothing, instead of exiting 0 on a frozen world. |
| `flight/485-per-surface-alpha.txt` | golden | The [surface] row #485 adds quotes all ten lifting or steering parts of the skiff on every --drag-log sample -- each one's own angle of attack signed into SHIP axes plus the dynamic pressure of the flow standing at it -- so a mirrored twin pair reads alike (wing_l and wing_r within 0.3 deg while the airframe is in the flow), the tailplane's -5 deg mount incidence shows as a 4.9-6.0 deg gap between tail and wing, the fin's angle IS the sideslip it is weathervaning against (within 1.2 deg of Beta on rows over 4 deg), and each part's q matches 0.5*rho*v^2 inside 8%. |
| `flight/490-skiff-trim-and-weathervane.txt` | golden | The skiff is the airframe the aero design point was written for: 568 kg on 24 m2 of AR-10.7 wing, a command pod stacked on a jet fuel tank, spawned at 80 m/s and 8.5 km, given full throttle for 20 s and then left alone: it trades that excess through one phugoid of 60..107 m/s and 8421..8905 m while its angle of attack never leaves +2.4..+3.1 deg, and settles back to +2.4..+2.5 with +0.55 m of static margin and the hull's along-flow bill BEHIND its balance point on every row. One second of rudder puts 5.2 deg of sideslip on it and the weathervane has it back inside 0.2 deg by t=37 s. On cruise rows the hull bill is Cd 0.37 on 0.80-0.81 m2, where the smooth spindle this replaced paid 0.11 on 0.87. |
| `flight/492-elevator-trim.txt` | golden | The same 569 kg skiff, with 12 deg of elevator trim authored on the parts and nothing else changed, holds +4.7..+6.0 deg of angle of attack through its phugoid with the stick released: the download that trims this airframe comes from deflection, and the standing bill is real (0.34-0.51 m2 of induced CdA while the hull is pointing into the flow, 0.87 the instant the rudder is kicked). The gravity-keyed bed spawns it at 80 m/s of GROUND speed, and Kerbin's column is worth 31.6 m/s at that band -- 19 deg off the spawn heading -- so the hull arrives with 52 m/s of air and this run stays inside its envelope and settles back after the kick. |
| `flight/498-air-hold-arrives-from-the-keyboard.txt` | invariant | Y in a flying skiff latches the AIR-prograde hold and a second press releases it: the toast fires, [slew] prints mode=air-prograde only between the two presses, and the law's own target vector is the hull's air-relative velocity (dot(nose, target) >= 0.99999), not the conic's. |
| `flight/498-air-prograde-hold-versus-the-orbital-hold.txt` | invariant | Latched to the AIR's prograde, a skiff spawned 8 deg off the wind puts its nose on the air and holds it there (Beta within half a degree on every row past t = 6 s, slew error 0.0025 rad); pressing Z at 20 s hands the same hull to the ORBIT's prograde and it settles 5.6 deg off the wind and stays there for a minute -- two holds, two aims, and only one of them is the direction a plane flies. |
| `flight/498-air-retrograde-aims-behind-the-nose.txt` | invariant | Latched to the air RETROGRADE, the law's target vector is anti-parallel to the hull's own nose (dot(nose, target) <= -0.9 on every row), while the same hull under the air prograde hold puts the same dot at +0.998. The sign is the whole of what the mode adds, so it is what gets pinned. |
| `flight/498-surface-prograde.txt` | invariant | A plane cruising inside an atmosphere reads two different progrades: the air-relative one sits 4.85-5.05 deg off the nose -- the same angle the aero law calls its angle of attack -- while the conic one sits 30.5-31.7 deg off, because the conic points where the ground is going rather than where the plane is flying. |
| `flight/541-booster-root-decoupler.txt` | invariant | Pressing a stage on a ship whose root part is the decoupler says which part cannot separate, instead of claiming the ship has run out of stages. |
| `flight/560-parked-hull-bills-nothing.txt` | invariant | A hull at rest on the ground is still standing in the air the file authors, and its bill is the wind's: the flow-derived columns print rather than dash, the force the row charges closes against its own q, Cd, area and shape bill, and the air's own readings (rho, T, p, a) print beside them. |
| `flight/563-roll-ailerons.txt` | invariant | A plane rolls with its ailerons: a pair of ailerons at the skiff's wing trailing edge answers the roll stick and banks the hull past 28 deg by t=3 s of a stick held from t=1 s, where before #563 nothing on this airframe could roll it at all. |
| `flight/571-stick-faces-the-root.txt` | invariant | W/S pitches about the ROOT's right axis and A/D yaws about its up axis, even when the hull's only wheel is mounted on its side. |
| `flight/573-hud-speaks-the-hull.txt` | invariant | The SURFACE window's pitch/roll/heading describe the hull the keys turn, even though the crew sit on a wheel that is rolled 90 deg about the stack. |
| `flight/580-three-rcs-keys-even-diagonal.txt` | invariant | Holding three RCS direction keys thrusts along the even diagonal, not with the last key holding the share. |
| `flight/595-rcs-turns-a-wheel-less-hull.txt` | invariant | With no wheels and no engine, a thruster ring holds prograde: it has authority, spends hydrazine to use it, and closes a stick disturbance. |
| `flight/610-ascent-100km.txt` | invariant | The ascent law flies a pad ship into a circular 100 km orbit on an airless body. |
| `flight/615-hull-under-its-own-weight.txt` | invariant | A pad hull whose thrust is below its own weight is refused on the first logged tick, not flown until the tanks empty on the ground. |
| `flight/616-switching-away-parks-the-ascent-mission.txt` | invariant | Switching to another ship parks an armed ascent mission and releases its hold on that hull; switching back resumes the same mission. |
| `flight/631-earth-air-in-flight.txt` | invariant | A hull flying through a body that authors atmosphere.layers gets that profile -- T, p and a change with altitude, stay mutually consistent, bill drag, and move both the hull's own lift slope and its airframe's profile CdA across Mach 1. |
| `flight/647-warped-hull-spends-electricity.txt` | invariant | A hull coasting on rails bills its generation and life support, can run its pool dry while warped, bills no wheel draw because no control pass runs out there, and says so once when the pool crosses empty. |
| `flight/648-killing-the-spin-stops-costing-power.txt` | invariant | Wheels bill what they deliver: this hull pays its full wheel rating while its drums carry the ask, and stops paying once an autopilot has arrived -- with its key still held down. |
| `flight/677-kill-rot-stops-a-ring-only-hull.txt` | invariant | Holding kill-rot on a hull whose only steering is its thruster ring asks for torque, spends hydrazine, and puts the spin down. |
| `flight/678-a-turn-rate-ceiling-coasts-instead-of-snapping.txt` | invariant | A latched 90 degree turn with SAS turn rate 6 deg/s asks for no more than that rate, cruises at it, and still arrives. |
| `flight/679-holding-a-stopped-ring-hull-does-not-drink.txt` | invariant | Holding kill-rot on a ring-steered hull that has already stopped drinks nothing, while the stop that got it there still costs. |
| `flight/688-earth-jet-bends-ground-speed.txt` | golden | Earth's wind profile is read at the hull, not at the ground: at the 8.5 km spawn the two rows interpolate to 32.0 m/s of air, so a hull trimmed at 44.9 m/s of airspeed spawns at 76.9 m/s over the ground and tracks east off lon 0. |
| `flight/688-mars-wind-shows-on-the-tape.txt` | golden | Mars's datum wind row is carried all the way to the bed at 6 km: a hull trimmed at 196.3 m/s of airspeed in 0.8 Pa of moving air tracks 205.7 m/s over the ground and runs east off lon 0, even though the wind barely pushes. |
| `flight/688-venus-wind-outruns-the-hull.txt` | golden | Venus authors a wind, and it moves the air rather than the hull: at 11.6 km the table interpolates to 18.7 m/s of air, so a hull that asked for 5.1 m/s of airspeed spawns at 13.5 m/s over the ground and drifts downwind (east, off lon 0) while pointing into the flow. |
| `flight/688-wind-bends-airspeed.txt` | invariant | With atmosphere.wind authored, a hull's airspeed is its speed through moving air rather than its speed over the ground -- a tailwind along its track makes it smaller -- and the wind a hull reads is the authored profile interpolated at its own altitude (10 m/s at 8.5 km) and HELD past the last row (20 m/s at 42.5 km); a bed that authors an airspeed adds the air's motion instead of being moved by it (53.9 m/s over the ground for the 44 it asked for). |
| `flight/693-trim-bed-speeds-follow-the-air.txt` | golden | A load-keyed spawn bed's speed comes from the body's air and gravity rather than from its circular speed: one authored 50.9 kg/m^2 lift-area load gives 44 m/s in Kerbin's 8.5 km air, 34 in Eve's 3.1 km air and 162 in Duna's 5 km at the same 0.1-of-air-top band -- within a few percent of the same hull's lift balance on the two subsonic worlds -- where the gravity-keyed cruise bed gives 33 m/s on Duna, a fifth of the speed that hull needs to make lift there. |
| `flight/709-a-start-ship-spawns-over-a-map-point.txt` | invariant | A start ship given lat/lon starts flying over that map point -- the surface readout reports the requested coordinate -- while keeping the bed's altitude, its air-relative speed and its science band. |
| `flight/713-heading-points-where-the-hull-is-going.txt` | invariant | [surfinfo]'s hdg= is a compass heading in equirect.h's convention: a hull cruising east along the equator reads an EASTERLY heading while its own longitude grows, so the readout cannot be mirrored east-west. |
| `flight/718-a-hull-on-the-ground-stands-in-a-wind.txt` | golden | Once the spawn tip settles (after 6 s), a landed hull reads the wind as tas and holds hs under 0.01 m/s while landed. |
| `flight/730-the-air-bills-each-surface-in-watts.txt` | invariant | Each [surface] row's watts= is that surface's share of the air's bill -- its q x its CdA x the flow speed standing AT it, for both what the pass charges a surface (its form drag and the induced price of its lift) -- so taking each part's CdA back out of its own watts adds the row back up to the [drag] line's Profile= PLUS its Induced= exactly: no part counted twice, none invented, none of the bill unassigned. It is never a rounded-to-zero placeholder while the hull is in the air, and the mirrored wing pair's watts differ wherever their q does, which is what one ship-wide figure would hide. |
| `flight/770-runway-brake-at-10x.txt` | invariant | A gear hull that rolls up under thrust at 10x warp brakes to a stop and stays stopped -- and at the speed it reaches, its own wings lift 85% of its weight off the tires, which is what the brake budget turns out to be short by, and briefly take it off the deck. |
| `flight/772-the-giants-and-titan-move-their-air.txt` | golden | A hull spawned on each of the five bodies #772 winds reads its authored wind at the spawn altitude: the airspeed stays the bed's own value while the ground speed takes the wind, at Jupiter by exactly the 150 m/s its sheet states. |
| `flight/809-transfer-plan-follows-the-active-ship.txt` | invariant | With a transfer target held, every plan the game prints belongs to the hull in control -- including the frames right after switching to another of your own vessels. |
| `flight/817-a-startship-alt-asks-a-height.txt` | invariant | --startship alt=<metres> opens a circular bed at exactly that altitude above sea level -- not the scenario's fraction -- with the air the profile has there, and says so on the Spawn line. |
| `flight/818-a-startship-alt-above-the-shell-rides-the-inertial-frame.txt` | invariant | --startship alt=<metres> on an orbit bed places the hull above the body's near-body shell in the body's own inertial frame, at exactly the asked radius, still circling that body. |
| `flight/850-runway-rest.txt` | invariant | A geared plane spawns wings-level on the runway and rests on its wheels without sinking or sliding. |
| `flight/851-runway-takeoff.txt` | invariant | A geared plane rolls down the runway under thrust and lifts off. |
| `flight/852-runway-brakes.txt` | invariant | A rolling plane stops when the brakes are applied. |
| `flight/853-runway-steer.txt` | invariant | Nose-wheel steering bends the ground track while taxiing. |
| `flight/854-station-propagates.txt` | invariant | Orbital buildings drive along their Kepler orbits (radius holds, position advances). |
| `flight/855-dock-spawn-coorbit.txt` | invariant | A ship spawned from a space dock stays nearby, at rest in the dock's frame. |
| `flight/856-orbital-gate-immovable.txt` | invariant | An orbital collider is live only near the ship, and the station stays on its orbit. |
| `flight/857-dock-present-while-paused.txt` | invariant | A space dock is positioned beside the ship at spawn even while the game is paused. |
| `flight/858-platform-spawn-rests.txt` | invariant | A ship spawned on the Venus balloon platform rests on the deck, at rest in the platform's frame. |
| `flight/859-platform-drifts.txt` | invariant | The balloon platform drifts east at the authored wind speed, a pure function of the clock, and a hull parked on its deck stays put. |
| `flight/860-platform-paused-present.txt` | invariant | The balloon platform is positioned beside the ship at spawn even while the game is paused. |
| `flight/861-parked-ship-keeps-deck.txt` | invariant | Switching away parks a deck ship on rails in the platform's frame; switching back wakes it onto the deck. |
| `flight/862-tall-ship-rests.txt` | invariant | A tall gearless rocket stands vertical on the platform and rests rigidly, not tips or slides. |
| `flight/863-dock-bubble-rest.txt` | invariant | A ship spawned beside the space dock rides its SoI bubble: at rest relative to the dock, like a ship on a pad. |
| `flight/864-platform-parked-rails-warp.txt` | invariant | A ship parked on the platform rides rails warp frozen in the platform's frame while the platform drifts. |
| `flight/865-platform-park-save-load.txt` | invariant | A ship parked on the platform saves its bubble-frame pose and loads back onto the deck. |
| `flight/873-c-target-list-carries-stations-and-ground.txt` | invariant | The transfer target list carries this body's orbital stations and its ground buildings alike. |
| `flight/873-transfer-to-an-orbital-station.txt` | invariant | The Target window plans a transfer to an orbital station: intercept only, and its authored orbit becomes the map's Target plane. |
| `flight/876-flying-hull-holds-its-frame.txt` | invariant | An airborne ship's turntable returns to the hull frame and stays there: the ground-frame weight decays to zero, the hull's own axes hold the turntable, and a slow low apex does not swing the frame back. |
| `flight/876-pad-camera-horizon-frame.txt` | golden | A landed ship's turntable lives in the local-vertical frame: its yaw axis is the local vertical, a left/right drag orbits instead of rolling, and panning down stops at the deck once the orbit radius reaches it instead of sliding under the body. |
| `flight/883-b-the-second-twin-station-is-the-one-you-aimed-at.txt` | invariant | Aiming at the renamed twin plans the second station's orbit, not the first station's. |
| `flight/883-twin-station-labels-get-their-own-target-rows.txt` | invariant | Two stations authored with one display_name become two distinct target labels. |
| `flight/891-sas-prograde-with-no-conic-refuses.txt` | invariant | SAS prograde on a hull with no conic refuses instead of steering at solver residue: the mode latches, every autopilot row says no-target, and none shows a heading being chased. |
| `flight/894-railed-hull-dashes-its-apsides.txt` | invariant | A hull on rails dashes its ascent apsides, inclination and burn node, and the harness reads all four as None. |
| `flight/898-warp-landing-hop-bills-ec.txt` | invariant | The warp hop that reaches the atmosphere pays for the sim time it spent coasting: the watts-times-seconds the warped rows show holds across the landing hop, not only between them. |
| `flight/900-ascent-row-dashes-an-inclination-without-a-plane.txt` | invariant | [ascent] dashes inc_eq while the state has no plane, on rows whose conic fields are numbers, and reads the polar 90 deg once the hull earns tangential speed. |
| `flight/900-sas-normal-at-the-star-resolves.txt` | invariant | SAS normal resolves a target on a Kerbol-centred conic instead of failing a magnitude bound, and steers along the conic's own normal. |
| `flight/900-sas-normal-with-no-plane-refuses.txt` | invariant | SAS normal on a near-radial Kerbin climb refuses instead of steering at a plane made of residue, and the drawn normal dashes on the same rows -- until the authored wind hands the climb sideways velocity of its own and the plane stops being residue. |
| `flight/919-mmb-pan-off-centre.txt` | invariant | An MMB drag pans the camera's aim without moving the camera: the focus sits off-centre at the cursor's rate, stops on the frame edge, holds that place in frame across an orbit, and a tap recentres it. |
| `flight/919-wide-lens-pan-reaches-the-corner.txt` | invariant | A pan stops at the frame edge whatever the lens: at fov 120 an over-reaching drag lands the focus exactly on that frame's corner, never outside it. |
| `flight/928-autopilot-presses-a-drained-stage.txt` | invariant | The ascent autopilot separates a drained stage by itself and still makes the ask. |
| `flight/937-staging-keeps-the-warp.txt` | invariant | Pressing the stage does not put the clock at 1x. |
| `flight/939-b-vacuum-stage-is-parked-not-cut.txt` | invariant | A dropped stage the sim is able to park is never cut loose. |
| `flight/939-far-stage-is-cut-loose.txt` | invariant | An uncrewed airborne stage beyond --cull-radius is retired, and the flown hull never is. |
| `flight/947-a-hidden-body-normal-force.txt` | golden | On an autopilot ascent the hull's hidden side bills real strip (SideCdA up to 36 m2 at the pad pitch-over), that force lands aft of the COM (SideCp < 0) on every row broadside enough for a weathervane argument, and the hull holds inside 3 deg of AoA in the fat air instead of the pre-#947 drift toward 5.5. |
| `flight/948-staged-dv-plan-never-rises.txt` | invariant | The flight delta-v readout is the ship's staged plan: it never rises across a stage press, it starts at the VAB's figure for the same build (minus the mass a flown ship carries and an authored build does not), and with one engine type left it agrees with the coarse single-burn figure. |
| `flight/960-atmospheric-ascent-gets-out-of-the-air.txt` | invariant | An autopilot ascent through Kerbin's air climbs out of the air and stays near the ask, instead of dying inside it. |
| `flight/962-deck-credits-only-the-air-above-it.txt` | invariant | An autopilot armed on an air platform schedules against the air above the deck, not the body's whole atmosphere. |
| `flight/972-recorder-window-reads-the-ring.txt` | invariant | The Recorder window opens empty, records only after Start, holds the ring against the mission clock, and Pause freezes the ring while the trace keeps writing. |
| `flight/977-deck-launch-starts-on-its-deck.txt` | invariant | An autopilot mission armed on an air platform starts grounded on the deck instead of failing in its first second. |
| `flight/982-arming-mid-flight-measures-the-climb-from-the-surface.txt` | invariant | An ascent mission armed on a hull already in orbit measures its turn from the surface, not from the tick it was armed on, and keeps the speed it had. |
| `flight/990-recorder-readout-puts-numbers-back.txt` | invariant | Clicking the Recorder graph pins a readout of that sample's readings on the mission clock, a toggled-on channel appears in it, Unpin releases it, and a drag pans without pinning. |
| `flight/1009-a-stage-dump-of-a-shipped-hull.txt` | invariant | --stage-dump prints every part's label and what a press does to it. |
| `flight/1010-a-staging-checker-flags-a-mis-authored-ladder.txt` | invariant | The staging checker counts the presses a bad ladder wastes and names the floor decoupler. |
| `flight/1010-b-fleet-report-checks-the-order-of-every-shipped-hull.txt` | invariant | --fleet-report runs the staging checker and the auto-stager over every hull and reports both verdicts. |
| `flight/1026-a-docking-window-says-why-a-dock-refuses.txt` | invariant | The Docking panel reports the gate that stopped a mate, and the pair it calls refused really does not mate. |
| `flight/1026-b-docking-window-blames-the-rails-not-the-ports.txt` | invariant | A dock whose target is still on the rails is reported as a rails state, in the gate's order, with no port figures invented for it. |
| `flight/1039-a-docking-window-says-go-when-the-hulls-mate.txt` | invariant | The Docking window reports a mate that already happened, names the hull that was absorbed, and stops claiming it once the moment has passed. |
| `flight/1039-b-undocking-takes-the-held-go-verdict-back.txt` | invariant | Pressing U after a mate stops the Docking window reporting a GO that is no longer true. |
| `flight/1040-stale-dock-arm-keeps-the-target.txt` | invariant | Cutting the armed port off the active hull drops only that half of the docking intent: the panel keeps naming the same target. |
| `flight/1042-rails-park-keeps-the-hull-s-spin.txt` | invariant | Parking a hull on rails and waking it keeps the spin it had: the docking dial's relative twist is the same figure on both sides of an F6 round trip, and not zero. |
| `flight/1050-a-a-flank-solar-panel-pays-by-the-face-it-shows-the-sun.txt` | golden | --power-log's solar= is the panel's area x the star's flux x its own facing, and it pays. |
| `flight/1050-b-a-body-between-the-panels-and-the-star.txt` | golden | --power-log's sunlit= turns off inside the body's shadow while the star's flux stays a number. |
| `flight/1050-c-the-sun-sets-and-a-lit-panel-goes-to-exactly-zero.txt` | golden | --power-log's sunlit= zeroes the panels' watts at an eclipse that the cosine would miss. |
| `flight/1056-rails-coast-turns-the-heading.txt` | invariant | A hull coasting on its conic turns through the spin it carries: its heading moves by about \|w\| x the time spent, monotone, and every row says the coasting rails produced it. |
| `flight/1062-stale-dock-target-leaves-with-the-port-it-aimed-at.txt` | invariant | Switching to the target hull and staging it drops both halves of the docking target and keeps the armed port. |
| `flight/1067-a-rcs-authority-dial.txt` | invariant | A hull's RCS authority dial caps what the translation keys ask for, without shrinking the nozzles themselves (#1067). |
| `flight/1067-b-rcs-authority-off.txt` | invariant | Dialed to 0, the RCS translation keys fire nothing at all (#1067) -- the handle a heavy hull needed to stop shoving its neighbours. |
| `flight/1067-c-pointing-alive-at-zero.txt` | invariant | With the RCS authority dial at 0 the translation keys are off, yet the same ring still turns the hull at its full rated authority (#1067, #595). |
| `flight/1069-a-flight-fov-scroll.txt` | invariant | In flight the wheel nudges the frustum where it has no other job (plain in free/first cam, ALT in orbit cam) while the orbit distance zoom survives; the value is this flight only -- the hub renders the configured FOV and Resume Flight restores the scrolled one. |
| `flight/1072-lander-legs-stand.txt` | invariant | A legged rocket spawns standing on its feet, stays there, and survives a quicksave/quickload. |
| `flight/1079-a-g-is-no-camera-key.txt` | invariant | Pressing G while piloting a ship changes nothing about the camera: same target, same distance, no camera toasts. |
| `flight/1097-a-wingless-lifting-body.txt` | golden | A chined hull section with an authored body_lift and no lifting surfaces flies on its own body -- \|BodyCdA\| above rounding on every row, its sign following cos(AoA), while SideCdA stays 0.00 (and SideArm dashes for want of a family), the surface-lift column \|L\| stays 0 -- Ld never beats a flat plate's ceiling, the sink stays far short of ballistic, and both prints of the arm that eventually tumbles the hull (BodyCp= its component along the nose, BodyArm= its own length) stay millimetres bounded by the section's own projection rather than a fabricated metre, enough to turn the hull on all three torque axes. |
| `flight/1119-a-rcs-ask-counts-bells.txt` | invariant | The RCS translation ask is the newtons the ring can bring to bear along the direction asked, not a sum of per-part ratings (#1119). |
| `flight/1119-b-rcs-bell-scarce-axis.txt` | invariant | Where the ring has only one bell that can push an axis, the ask drops to that bell instead of printing a shortfall the hull could never serve (#1119). |
| `flight/1124-a-pointing-dial-dims-the-rows-not-the-ring.txt` | invariant | A hull's RCS attitude dial caps how much of its ring may steer without re-rating a single nozzle: the live authority falls, the hardware figure does not (#1124). |
| `flight/1124-b-two-rcs-dials-compose-on-one-ring.txt` | invariant | The keys' dial and the pointing dial share one ring and compose instead of fighting: half the keys still asks 60 N, and the bells it leaves still steer at half (#1124, #1067, #595). |
| `flight/1124-c-translation-keys-alive-at-pointing-zero.txt` | invariant | With the pointing dial at 0 the same ring still pushes at the full ask: the two RCS doors are independent and only the steering half went dark (#1124). |
| `flight/1124-d-pointing-dead-at-pointing-zero.txt` | invariant | With the pointing dial at 0 neither SAS nor the manual stick can turn this hull with its ring: no torque spent, no hydrazine burned, and the tap that would have spun it does nothing (#1124). |
| `flight/1126-a-half-dialed-ring-spends-half.txt` | invariant | At half pointing authority this ring spends half of what flight/677 spends at full on the same press: 69 N m of torque at 1.05 rad/s^2 and 0.028 kg/s of hydrazine (#1126). |
| `flight/1148-b-legacy-settings-inherit-the-new-brackets.txt` | invariant | A settings.json written before the brackets moved still hands '[' and ']' to the fleet rather than to camera speed. |
| `flight/1148-brackets-cycle-ships.txt` | invariant | [ steps the active ship backwards and ] forwards, wrapping around the fleet, and the Controls window shows both brackets on the ship slots and -/= on camera speed. |
| `flight/1151-a-pre-docked-hull-splits-in-two.txt` | invariant | A ship def that carries a dock can be taken apart in flight. |
| `flight/1151-b-pre-docked-pair-mates-back-together.txt` | invariant | An authored seam is a real dock: take the pair apart and the docking rules put it back. |
| `flight/1153-a-dock-snaps-the-seam-shut.txt` | invariant | A pair that captures tilted welds straight: the donor is moved by about the air and the tilt, and the mated seam is left with neither. |
| `flight/1154-a-add-a-key-to-a-slot-without-losing-the-others.txt` | invariant | The Controls window can add a key to a slot that already backs keys, so rebinding costs the rest only when the player asked for that, and both keys of the slot then step the fleet. |
| `flight/1158-a-legs-stand-close-to-their-feet.txt` | golden | A landed hull floats on suspension that has neither gone slack nor reached its bump stops, and its drawn footpads sit 0.03 m off the ground. |
| `flight/1158-b-gear-stands-close-on-the-runway.txt` | golden | A geared hull's drawn tyres sit 0.03 m off the runway, with suspension stroke left over. |
| `flight/1158-c-short-strut-catches-a-hop.txt` | golden | A legged hull that hops off its pads and comes down at 6 m/s does not reach its bump stops, tip, or keep bouncing. |
| `flight/1164-a-alt-dims-rcs-authority.txt` | invariant | Holding Alt cuts RCS authority to a third -- the translation ask AND the pointing rows -- without re-rating the ring, and letting go brings the whole ring back (#1164). |
| `flight/1164-b-alt-composes-with-the-rcs-dials.txt` | invariant | Alt's third multiplies the Systems dials rather than replacing them: a hull dialed to 50 % and held with Alt asks a sixth, and the pointing rows take the same two cuts (#1164, #1067, #1124). |
| `flight/1184-parked-lander-holds-at-warp-10.txt` | invariant | A legged hull parked on the pad stays parked when time accelerates: the wind pushes on it and its footpads hold it. |
| `flight/1206-xr2-throttle-open-envelope.txt` | golden | The XR-2 is the hull that carries the 2 m jet -- 0.35 m2 of mouth, a 700 m/s nozzle, a 105.0 kN machine, a 1.4 kg/s pump. 4044.2 kg of tanks-full hull spawned at 84.9 m/s and 8.5 km with the throttle pinned open for 90 s: on EVERY row the thrust the sim actually arms -- [drainlog]'s own figure -- is the single-stream 1/2 rho A (v_e^2 - v^2) for that mouth, to within 2.4%, and the drain that pays for it runs 0.452 kg/s at 224.7 m/s in the low field and 0.227 kg/s at 63 m/s up at 12.5 km. One stream, metered against the air the mouth catches, at both ends of the arc -- and the hull stands in front of that mouth: the silhouette lets the flow reach none of its 0.35 m2, so the engine is credited air its own hull is blocking (#1207). |
| `flight/1211-held-alpha-polar-of-the-xr2.txt` | golden | Trimming nothing but its own authored elevator, the XR-2 holds its angle of attack to a tenth of a degree for the 14 s after the spawn transient, and its bill at that angle is 2.55 m2 of body form against 0.40 m2 of surface profile and 0.50 m2 of induced -- 74% of it the hull, which is the bar #1211 says a shaping claim has to move. |
| `flight/1215-heavy-plane-rolls-off-the-runway.txt` | invariant | A 4 t plane stands on its springs and rolls down the runway and leaves it. |
| `flight/1216-a-heavy-hull-caught-by-its-struts-at-a-12-m-s-sink.txt` | invariant | Dead bed (#1522): no scripted hold reaches the 12.5 m/s arrival since the runway grew, so this red witnesses the missing arrival bed, not the springs that used to hold it. |
| `flight/1216-b-heavy-hull-sinks-through-its-struts-at-a-20-m-s-arrival.txt` | invariant | Dead bed (#1522): no scripted hold reaches the 20.8 m/s arrival since the runway grew, so this red witnesses the missing arrival bed, not #1216’s struts. |
| `flight/1219-a-hinge-cannot-snap-past-its-rate.txt` | invariant | Every control surface moves at or under its authored hinge rate, and its travel stop is still reachable -- the [ctrl] row's maxrate= witness never exceeds the shipped 600 deg/s default. |
| `flight/1221-drag-row-names-the-speed-it-billed.txt` | invariant | The [drag] row prints the air-relative speed its own forces and Mach were paid on (tas=) and the flow-frame force pair behind Ld= (FlowL=/FlowD=), and those close against \|F\| on every billed row. |
| `flight/1223-a-start-ship-spawns-at-an-angle-of-attack.txt` | invariant | aoa= hands the hull the angle of attack the aero law measures (+ = nose above the flow), while pitch= leaves that angle at zero and moves the flight path instead. |
| `flight/1225-a-wind-on-the-pilots-left-reads-beta-negative.txt` | invariant | A hull parked on Kerbin's northern airstrip prints a negative Beta, because the westward belt arrives from the west and the west is 130 deg to the pilot's left. |
| `flight/1225-b-wind-on-the-pilots-right-reads-beta-positive.txt` | invariant | A hull parked on Kerbin's equatorial airstrip prints a positive Beta, because the westward belt arrives from the west and the west is 18 deg to the pilot's right. |
| `flight/1236-xr2-takes-off-and-holds-its-line.txt` | golden | The XR-2 releases its brakes, rolls 11 s down the 2000 m runway and leaves it at 117.6 m/s, and with its lever held at 0.4 it climbs to its ceiling -- cresting 6995 m near t=400 with its per-ten-second climb decaying from 221 m to 17 m -- while holding an angle of attack inside 2.70..2.90 deg on every row from t=60 on, trading its airspeed inside 111..137 m/s, and on every row the thrust the sim armed is the single-stream law for its 0.35 m2 mouth at 40% of the machine. |
| `flight/1243-a-target-window-defaults-to-no-plan.txt` | invariant | A selected target says why it has no plan, and the checkbox is what buys the plan back. |
| `flight/1243-b-hsi-readout-points-at-the-strip-it-chose.txt` | invariant | A hull that selects a ground building as its target gets an HSI card whose needles point at the strip it chose, which refuses in words until a strip is picked, and the docking panel keeps its own verdicts rather than being taken over. |
| `flight/1243-c-a-ground-target-plans-nothing.txt` | invariant | A ground target selected with planning asked for prints one refusal instead of a solution, takes no Lambert run, and gives the orbit map no plane. |
| `flight/1250-a-cycling-ships-keeps-every-hull-on-its-conic.txt` | invariant | Cycling the active hull leaves every other hull on its own conic, to within its printed velocity. |
| `flight/1251-a-start-ship-stands-off-its-bed.txt` | invariant | --startship ahead=/side=/up= moves a circular bed's place and leaves its state alone, and says the ask on the Spawn line. |
| `flight/1251-b-two-hulls-start-ten-metres-apart-on-one-bed.txt` | invariant | Two --startship entries on one orbit bed, the second asking side=-10, open exactly 10 m apart. |
| `flight/1251-c-space-dock-spawn-stands-off-the-dock.txt` | invariant | Two ships on one space dock, the second asking ahead=12 side=5, park 12 m along the track and 5 m across it rather than in each other. |
| `flight/1251-d-a-deck-refuses-a-spawn-offset.txt` | invariant | ahead=/side=/up= on a surface-pad start ship is refused at boot, naming the space dock as the pad that does take one. |
| `flight/1251-e-an-offset-out-of-the-air-refuses.txt` | invariant | ahead=/side=/up= on a load-keyed bed is refused at boot when the stood-off height has no air, naming that height. |
| `flight/1251-f-an-offset-out-of-the-rotating-frame-refuses.txt` | invariant | ahead=/side=/up= is refused at boot when the stood-off height leaves the body's near-body shell, naming the shell's edge. |
| `flight/1253-a-hsi-card-turns-with-the-hull.txt` | invariant | The HSI card is heading-up rather than roll-up: a hard right roll moves its bank pointer to the right of the index and caps it at the end of its scale, while the compass rose stays put on the nose. |
| `flight/1254-a-gear-lands-gentle-upright.txt` | golden | A geared plane that hops and rolls out stands upright on its springs, nose wheel clear of the deck, never bottomed out. |
| `flight/1254-b-spaceplane-lands-gentle-upright.txt` | golden | A 4 t spaceplane that hops and rolls out stands upright on its sized springs, nose wheel clear of the deck, never bottomed out. |
| `flight/1255-an-hsi-needle-past-its-scale-says-so.txt` | invariant | An HSI needle clamped past its full scale gets off-scale chevrons outside the deviation box on the side the bar is pinned to, logged as the outermost apex pixel (oslax=/osgly=) and the count (osln=/osgn=), while a needle inside its scale and a field with no bar at all report no mark. |
| `flight/1258-drag-row-splits-its-torque-onto-the-hulls-axes.txt` | golden | The [drag] row resolves its aero torque onto the hull's roll/pitch/yaw axes (tauR=/tauP=/tauY=), those three close against \|tau\| on every billed row, and on this runway roll the yaw axis carries up to 1217 N m that \|tau\| hides inside a 2732 N m bill and turns the hull 18 deg off its heading. |
| `flight/1259-a-a-no-input-roll-keeps-every-tyre-loaded-inside-the-strip.txt` | invariant | A geared hull rolling down the runway with no flight-control input keeps all three tyres on the deck below rotation speed. |
| `flight/1260-ground-log-reads-the-forces-under-a-parked-hull.txt` | golden | A parked skiff's --ground-log rows carry its weight across three tyres on the deck's one level normal, scrub nothing, and net a moment under 60 N m. |
| `flight/1262-a-the-same-ground-roll-twice-gives-two-different-runs.txt` | invariant | Two boots of one ground-roll command must answer the same rows. On the shipped async ground they still disagree from t=0.1-6.6 s -- 607 to 1,170 of 31,014 compared lines per pair, every one of them a [terrain] row, because how far the async worker reached at a sim instant is still a function of the machine -- so this case asserts by failing until #1262's decision lands, even though every physics row now matches. |
| `flight/1265-a-an-undock-button-on-a-docking-port-takes-the-controls.txt` | invariant | Right-clicking the far port of a pre-docked pair and pressing its "Undock here" button splits that joint and switches control to the hull that owns the clicked port. |
| `flight/1265-b-the-near-port-undocks-without-moving-the-controls.txt` | invariant | Clicking the near port's "Undock here" cuts the same joint but leaves the player flying the hull they were in -- no ship switch. |
| `flight/1266-a-legged-hull-hops-the-same-at-10x.txt` | golden | At --time-accel 10 a leg-part hull throttled off the pad and back rocks on the same clock as at warp 1: \|w\| peaks at 1.019 rad/s 2 s in, and per substep the struts take the catch at 0.143 m of a 0.150 m stroke without ever passing it. |
| `flight/1266-b-leg-hops-the-same-at-1x.txt` | golden | At warp 1 the leg-part hull's powered hop peaks at 1.019 rad/s 2 s in and all four legs load through the catch, the same figures flight/1266-a reads at --time-accel 10. |
| `flight/1268-a-a-gentle-looking-catch-is-solid-on-its-bump-stop-for-six-substeps.txt` | golden | Dead bed (#1522): this per-substep read of 1216-a’s gentle catch quotes a flight the grown runway cannot fly, so its red witnesses the missing arrival bed. |
| `flight/1268-b-the-drawn-wheel-goes-through-the-runway-at-a-20-m-s-arrival.txt` | golden | Dead bed (#1522): this per-substep read of the 20.8 m/s arrival quotes a flight the grown runway cannot fly, so its red witnesses the missing arrival bed. |
| `flight/1269-a-ten-x-answers-at-the-same-rate-as-one-x.txt` | invariant | At --time-accel 10 the ground laws still answer on a 1/180 s substep: one second of sim holds 180 distinct contact instants, the same 180 warp 1 produces. |
| `flight/1275-a-a-hull-stands-on-the-mountain-pad.txt` | invariant | A hull parked on Kerbin's mountain pad rides its deck 2.1 km above the sea, steady. |
| `flight/1275-b-the-far-strip-spawns-nose-along-its-deck.txt` | invariant | A hull on wheels spawned on Kerbin's antipodal airstrip stands wings-level on a deck 1785 km from home, nose along the strip. |
| `flight/1275-c-gear-on-the-northern-strip.txt` | invariant | A plane on its gear stands on Kerbin's northern airstrip with the same suspension it has at home. |
| `flight/1276-a-the-runway-puts-the-burnt-fuel-back.txt` | invariant | A landed hull that has burnt jet fuel gets every tank back to the ceiling its PartDefs author when its capsule card's "Refuel ship" button is pressed. |
| `flight/1276-b-a-hull-in-the-air-cannot-be-refuelled.txt` | invariant | The capsule's "Refuel ship" button refuses a flying hull in as many words and leaves its tanks alone. |
| `flight/1276-c-the-pad-tops-up-what-the-hull-spent.txt` | invariant | A parked hull at a runway that only spent battery comes back to full on EC, and the line that names the deck lists only that resource. |
| `flight/1285-a-a-17-megametre-leg-is-measured-over-the-ground-not-through-the-planet.txt` | invariant | A leg long enough for the straight line to the field to run under the surface carries two ranges on one row, shows the ground one, and counts an ETA in the hours the flight takes rather than the hours the chord implies. |
| `flight/1286-a-hsi-card-marks-the-place-as-well-as-the-heading.txt` | invariant | A hull sitting off to the side of its strip gets an HSI card that marks the way to the deck as well as the way a landing at the approached end is flown: the lozenge rides the rose ring at the bearing to the deck, some 87 deg from the course line, and the two figures cannot be mistaken for one another. |
| `flight/1287-a-flown-past-the-abeam-line-the-card-dashes-an-end-instead-of-swapping-it.txt` | invariant | A hull flown across a strip's abeam line gets its runway designation, localizer bar and off-scale chevrons DASHED through the stretch where the two ends sit closer together than the card's own course hair, so the bar never jumps to the other edge of its box; it names an end on both sides of that stretch, and the two ends it names are different. |
| `flight/1290-a-drag-row-says-which-way-across-the-hull-the-air-pushes.txt` | invariant | The [drag] row resolves the whole aero force on the hull's own axes (Fright=/Fup=/Fnose=), those three close against \|F\| on every billed row, and on a hull stood broadside to an authored wind the across-hull push is positive (pilot's right) and rises with airspeed. |
| `flight/1290-b-a-hull-pointed-into-the-wind-gets-no-side-push.txt` | invariant | With the hull stood along Earth's authored surface wind (O'Hare, spawn hdg 91.4), the [drag] row's across-hull force stays under a tenth of the total aero force that row bills at every airspeed above tas 30 m/s (the run reaches 105 m/s) -- the mirror of the JFK rows, which sit over half -- and Beta stays inside 2 deg. |
| `flight/1291-a-hsi-on-a-real-earth-leg-the-field-and-the-runway-are-96-deg-apart.txt` | invariant | A hull flying toward Frankfurt from Heathrow gets an HSI card whose place mark rides the top index while its course line sits 96 deg away 653 km out, and whose ground track is read in the hull's own plane, so the dot sits beside the mark rather than degrees off it. |
| `flight/1301-d-a-pushed-flights-pitch-stops-ride-the-snapshot.txt` | invariant | Resume Flight must keep the pitch a flight parked at its +side stop, even after an excursion with a narrower band. |
| `flight/1302-a-a-drawn-strut-wears-its-sleeve.txt` | golden | A painted geared hull draws an oleo sleeve spanning exactly the air its struts slide. |
| `flight/1305-a-gear-latch-refuses-while-bearing.txt` | golden | A hull that is bearing on its gear cannot stow it -- parked or rolling -- and the springs keep carrying it. |
| `flight/1305-b-stowing-gear-sheds-its-wheels-not-its-mass.txt` | golden | Stowing the gear in flight takes the wheels out of the hull -- silhouette and Cd drop, mass does not, and the compound still reproduces the part assembly. |
| `flight/1305-d-stowing-gear-in-vacuum-holds-its-attitude.txt` | golden | Stowing the gear in vacuum leaves the hull's rotation alone: gravity pulls each folded kilogram from the seat the body carries it in, so tidal torque and \|w\| stay at their pre-press level. |
| `flight/1309-a-a-hull-that-came-down-on-its-skin-can-put-its-gear-down.txt` | golden | G folds gear that carries nothing and refuses gear that carries the hull, so a hull that lands gear-up can stand back up on its gear. |
| `flight/1310-a-a-hull-whose-root-part-is-a-wheel-cannot-fold-it.txt` | golden | The gear latch refuses to fold a wheel that has no part above it to carry its mass, instead of leaving a collider nobody can see. |
| `flight/1313-a-a-hull-that-stages-away-its-gear-lets-its-latch-down.txt` | golden | When a separation takes a hull's only landing gear, the stow latch goes back down with it instead of staying up with no row to show or press. |
| `flight/1318-a-runway-never-lays-down-a-hull-with-no-wheels.txt` | invariant | A def with no gear part spawned at a RUNWAY site keeps the vertical pad pose: nose 90 deg up, height unchanged, still "landed". |
| `flight/1322-a-the-ground-arrives-on-a-sim-tick-not-a-wall-clock-tick.txt` | invariant | With --terrain-sync a parked hull stands on finished ground from the first logged second -- the terrain tree's collision count never moves mid-run -- and once settled it reads exactly 0.00 m/s. |
| `flight/1326-a-two-runs-of-one-command-answer-the-same-rows.txt` | harness | RUNS 2 spawns the same ARGS twice from a swept scratch dir and demands line-for-line agreement apart from the run's own timing -- here all 157 compared lines identical -- which is the pin #1262 asked for and no single-spawn case can make; the same rig on the shipped async ground disagrees with itself instead (43 of 157 lines, measured). |
| `flight/1327-a-a-legged-hull-keeps-the-pose-its-legs-stand-on-at-a-strip.txt` | invariant | A def with landing legs and no gear part, spawned at a RUNWAY site, keeps the vertical pad pose its legs are stable on -- 90 deg up, 2.625 m over the deck, all four legs compressed -- rather than being laid onto the strip where its legs hang 2.27 to 6.09 m clear of it. |
| `flight/1328-the-force-ledger-closes-on-the-force-the-ship-was-billed.txt` | invariant | --force-log bills every force the last substep applied, splits it into air and non-air by kind, and its aero subset sums -- both in the printer's doubles and in a Python re-add of the printed rows -- to the force and torque the hull was billed, on a shipped hull whose aero includes the hidden-body strips the unit bench has none of. |
| `flight/1333-a-vacuum-burn-bills-every-kilogram.txt` | invariant | --record's flow/veff/fpd columns reproduce --drain-log's rate and newtons, account for the mass the hull lost, and stop the instant the burn does. |
| `flight/1333-b-jet-cruise-prices-push-and-costs-per-metre.txt` | invariant | --record's flow/veff/fpd columns hold up in air: they match --drain-log, fpd divides by airspeed and not ground speed, and the two ratios dash before the engine is lit. |
| `flight/1337-a-a-warped-trace-says-which-seconds-it-covers.txt` | golden | Every trace row carries the mission clock beside the run clock, so a warped file still says how many seconds of flight its columns are per. |
| `flight/1345-a-approach-gates-step-down-the-runway-funnel.txt` | invariant | Flying in toward the chosen strip, the world carries ten gate squares along that strip's 3 deg funnel at a step that sits on a round rung instead of sliding with range, they are wider than they are tall, they stay on one funnel all the way in, and the gate the hull is level with counts down as the hull closes. |
| `flight/1345-b-too-far-out-the-approach-gates-refuse-with-the-cards-own-word.txt` | invariant | Flying in from 20 km, the approach-gate ladder refuses while the HSI card cannot answer for the strip, then comes on at that strip's own reach on the 2 km rung with nine of its ten squares standing on answered ground, and never draws a square the card has refused. |
| `flight/1346-a-earth-approach-gates-keep-their-vocabulary-at-145-km.txt` | invariant | A hull 145 km out from an Earth airfield, sitting on its 3 deg path, gets the full ten-gate ladder -- 20 km rungs, 4 x 2 km squares, the rung 13.8 % of its range, and its near gate 2.6 half-widths away, which is the same picture (42 deg) a Kerbin hull sees at 2.6 half-widths -- so the ladder's self-similarity is in ratio, measured in flight rather than from a probe. |
| `flight/1347-a-the-eta-corner-counts-down-and-dashes-past-closest-approach.txt` | invariant | The HSI card's bottom-right corner counts an ETA down as the hull closes, is the range the card shows over that range's own rate, says it as a time on the shipped world's clock, and dashes once the hull is past the strip and receding -- while the card itself keeps drawing. |
| `flight/1347-b-the-eta-corner-says-which-clock-day-a-leg-arrives-on.txt` | invariant | A flight whose estimate crosses the end of the world's clock day shows the arrival as a time with a +1 day suffix, and drops the suffix as the estimate tightens back inside the day -- the two spellings #1347 asked for, on the shipped calendar. |
| `flight/1353-a-the-force-ledger-names-who-paid-and-who-got-no-row.txt` | invariant | --force-log names the def behind every force row, and prints a row for every part that got no bill of its own naming the route that left it out -- so the ledger accounts for all 15 of xr2's defs across a gear latch, instead of only for the parts that happened to pay. |
| `flight/1360-the-drag-row-carries-q-and-the-worst-q-it-has-stood-in.txt` | invariant | Every billed [drag] row prints q= equal to its own rho and tas, on the air-relative speed rather than the ground speed, and qpeak= is a running maximum over the hull's life rather than a second reading of the same instant. |
| `flight/1366-a-wind-tunnel-prints-a-polar-for-a-shipped-hull.txt` | invariant | --aero-sweep poses one shipped hull, moves the air through it, and writes a polar file with no harness -- every row answering the angle it was asked through the law's own measurement at any sideslip, every row closing on the force the pass billed, q equal to half rho v-squared at the asked air-relative Mach, the lift curve strictly rising with alpha in every slice and crossing zero in every slice, and sideslip loading the fin bill while the mirror torques reverse. |
| `flight/1366-b-wind-tunnel-dashes-what-the-law-refused-to-measure.txt` | invariant | --aero-sweep at a flow the law cannot score writes "-" for exactly the cells the pass refused (aoa, beta, Cd, A, SideCdA, BodyCdA, CpL, and since #1373/#1387 the six station/lever columns SideCp, SideArm, BodyCp, BodyArm, CpLArm, FormArm) and keeps numbers for the bills the parts paid outside that gate (Profile, Induced, CLa, SM, FormCp), which still move with the asked alpha. |
| `flight/1366-c-wind-tunnel-bills-each-point-not-a-blend-of-neighbours.txt` | invariant | --aero-sweep bills every grid point from its own projection, so mirrored pairs agree exactly on the columns the silhouette pass produces, and the rows still respond to the sideslip they were asked for. |
| `flight/1373-a-rate-row-with-no-line-of-action-prints-no-arm.txt` | invariant | On a posed --aero-sweep polar of a shipped hull, a pitch rate bills crossflow the straight stream does not (SideCdA 0.595 at alpha 0 / rate +1 against 0 at rate 0) while those parts push against each other, so that row DASHES SideArm instead of printing the 8.39 m its torque-over-net-force quotient would print, its rate siblings at alpha 4 and 8 keep their 0.26 m and 0.50 m arms, and no arm at all is quoted where no family bills. |
| `flight/1375-a-the-wind-tunnel-finds-the-skiff-at-its-design-point.txt` | invariant | --aero-sweep over res/ships/skiff_trim.json at 7000 m and 40.8 m/s brackets the zero pitch moment inside +4.76..+4.80 deg -- the angle the design doc says the hull holds -- and reads L/D 8.15, a bill of 0.39 + 0.60 + 0.33 m2 and static margin +0.552 there, matching the four numbers the doc measured off a 400 s log; the curve around that point rises, turns over inside the grid and stays under its ceiling. |
| `flight/1375-b-the-wind-tunnel-finds-the-xr2-at-its-design-point.txt` | invariant | --aero-sweep over res/ships/xr2.json at 8500 m brackets the zero pitch moment inside +2.96..+2.98 deg at Mach 0.3 and +3.00..+3.02 deg at Mach 0.45 -- the angle flight/1211 holds in a flown polar -- and reads L/D 2.08, Cd 0.4426 on 4.787 m2, 0.395 m2 of profile, 0.472 m2 of induced, 2.54 m2 of hull form and static margin +0.678 at its design row; pairing the slices gives Prandtl-Glauert on the lift slope and PG-squared on induced drag to the last digit while the static margin, silhouette and form coefficient do not move at all. |
| `flight/1375-c-a-stack-with-no-lifting-surface-bills-exactly-no-lift.txt` | invariant | --aero-sweep over res/ships/heavy_asp.json -- 51 parts, no lifting or steering surface anywhere in the tree -- writes a brick polar: both surface bills and the lift slope exactly zero on every row, the static margin column dashed, lift at zero alpha no bigger than an ULP of the union drag vector and that vector alone in the ledger, the -6 and +6 rows exact mirrors of each other, and L/D never reaching 1.0 anywhere on the grid. |
| `flight/1377-a-a-posed-polar-asked-to-turn-reads-its-own-damping.txt` | invariant | --aero-sweep with --sweep-rate over the unwinged heavy_asp stack brakes its own rotation at both zero and 45 deg angle of attack: dtauP/drate is negative at each angle and the two slopes agree within 2%, the pitch moment is exactly odd in the rate while the drag is exactly even and higher than the steady row, and a 0.2 rad/s spin wakes 39 ledger forces and 227 N of lift on a hull that books one force and zero lift flying straight -- and on those spinning rows the crossflow family DASHES its Arm (4.25 m2 billed, 74 485 N m, no line of action) while the axial family numbers 0.072 m beside a 5.79 m station, up from 3.59e-11 m at rate 0. |
| `flight/1378-a-a-hull-lift-dial-turns-the-hull-up-and-nothing-else-moves.txt` | golden | --hull-lift-scale 2 reaches a real airframe through the CLI and doubles it to the last digit: BodyCdA and ClA are exactly twice their 1x values at both 6 and 12 deg angle of attack and CLa doubles with them, while the swept silhouette (CdA), the blended cd and the static margin stay bit-identical to the 1x run, so the dial is a difficulty opinion about the hull and not a re-author of it. |
| `flight/1380-a-stacking-two-shipped-hulls-diverges-at-level-flight.txt` | invariant | --aero-sweep over res/ships/two_hulls.json -- liftbody_4m with liftbody_2m below it, 196 kg -- bills the hull-lift kernel's shape (no force to arithmetic dust at alpha 0, all of its slope there), a near-antisymmetric 2 kN m form-drag couple at +-30 deg, and a static margin of -0.183 m at level flight, which is the fix criterion and reads RED until the geometry changes. |
| `flight/1380-b-a-lifting-stack-brakes-its-own-rotation-at-every-attitude.txt` | invariant | --aero-sweep with --sweep-rate over res/ships/two_hulls.json -- two lifting hulls, 196 kg -- dtauP/drate is negative on every row from 0 to 80 deg angle of attack (-134.1 to -27.2 N m per rad/s) and weakens monotonically with alpha, the rate term is odd in the rate about the steady row to 0.08 N m, and the drag's own rate dependence stays under 0.4% of the drag. |
| `flight/1384-hull-terminal-drop.txt` | golden | A coasting hull falls at its own terminal velocity: the aero force settles to the weight while rho rises and speed falls. |
| `flight/1384-tanker-broadside-fall.txt` | golden | A hull dropped broadside to its own fall pays for its flanks through the #947 crossflow term (SideCdA peaks at 24.3 m2, every row past 30 deg bills more than 6 m2, every row inside 10 deg bills under 3, and that normal force always lands aft of the COM), swings back through its own flow and damps down, and its total aero force per q reaches 71 m2 against the ~38 m2 the same hull presents head-on. |
| `flight/1387-a-an-axial-nose-station-is-not-an-axial-lever.txt` | invariant | CpL= and FormCp= are stations along the nose and the axial force points along the flow, so a posed polar prints CpL +4.72 m beside a 0.178 m lever (26x), CpL is the same 4.7189026 m at rate 0, 1, 2 and 4 rad/s while the lever runs 0.18..0.77 m and buys 5% then 48% of the row's pitch, and the wings' planform bill splits FormArm 0.113 from CpLArm 0.178 -- none of which the station columns can say. |
| `flight/1387-b-a-hull-that-is-the-whole-shape-bills-one-axial-family.txt` | invariant | On a posed polar of a hull with no lifting or steering surface, CpL==FormCp and CpLArm==FormArm on every row (Profile 0.000, so there is no planform family to split them); head-on the axial lever is nil (4.25e-11 m) against a +0.2076 m station and a 0.00 tauP, while the same alpha posed at 2 rad/s buys -1251.6 N m; off the head-on corner the lever outruns the station (0.244 m against 0.037 m at alpha 60); and dead broadside the two are the same length to nine digits, which is the corner the first cut of this feature wrongly cited as the diverging one. |
| `flight/1388-a-the-panel-that-quotes-a-station-also-quotes-its-lever.txt` | invariant | The Game Debug aero rows' SideCdA and FormCp lines carry the same numbers the [drag] row prints for each family, to the panel's two decimals, and its Body row dashes exactly where the log dashes. |
| `flight/1388-b-the-aero-readout-paints-in-game-debug.txt` | invariant | The flight-state aero rows register inside Game Debug, none is clipped, the window stays inside the viewport, and none of them sits in the Telemetry plot window. |
| `flight/1388-c-a-lifting-hull-puts-a-real-number-in-the-body-row.txt` | invariant | On a hull that actually lifts, the Game Debug Body row prints the log's BodyCdA beside a VALID (not dashed) BodyArm, and swapping the CdA and Cp cells or turning a real 0.00 into a dash reddens it. |
| `flight/1388-d-game-debug-folds-the-aero-block-and-the-wheel-brings-it-back.txt` | invariant | At a short viewport Game Debug's lower aero rows start clipped and the wheel brings them into the client area painted, with none of them lost. |
| `flight/1393-a-no-signed-zero-in-the-aero-panel.txt` | invariant | No row in the Game Debug window prints a rounded zero wearing a minus sign. |
| `flight/1471-a-cut-hull-loses-its-rail.txt` | invariant | The orbital map drops a retired hull's cached rail and keeps every live hull's (#1471). |
| `flight/1487-a-hard-impact-prints-flash-lines.txt` | invariant | A hull that hits terrain at hundreds of m/s prints per-part [flash] lines with the pre-solve closing speed, impulse and compound part. |
| `flight/1496-a-banked-deck-edge-is-a-ramp-not-a-kerb.txt` | invariant | Dead bed (#1535): from the #1533 tenth-along spawn the deck edge is a 1.6 m kerb, so this red witnesses the near-end bank, not the mid-deck ramp #1496 graded. |
| `flight/1521-a-a-hull-without-gear-parked-on-a-deck-stays-on-it.txt` | invariant | A hull with no gear at all, resting on a pad deck, comes to rest there instead of walking off it. |
| `flight/1522-a-an-air-bed-over-a-named-point-starts-over-the-ground-there.txt` | invariant | A flying bed asked at a lat/lon stands at the asked height over that point instead of being refused for the body's tallest mountain, and falls onto its gear there. |
| `flight/1522-b-an-air-bed-inside-the-named-point-s-ground-refuses-with-its-own-number.txt` | invariant | An air bed asked below the ground at the lat/lon it named is refused at boot, and the refusal names that ground rather than the body's peaks. |
| `flight/1522-c-the-asked-height-keys-the-arrival-sink-rate.txt` | golden | The same flying bed asked 22 m higher over the same point arrives at more than twice the sink rate and the gear still holds the hull up with stroke left over. |
| `flight/1526-a-the-shipped-pad-deck-is-a-level-plate.txt` | invariant | A shipped pad's deck collision is one flat plate: walked 1.5 km along ksc_runway it reads level to 0.1 deg and spans half a metre of height while the ground under it spans two. |
| `flight/1533-a-a-runway-spawn-stands-ten-percent-along-its-deck.txt` | invariant | A hull spawned on a RUNWAY site stands 10% of the deck in from a threshold with the other 90% ahead of it, whatever azimuth it was asked to face; a point pad answers no deck figure at all. |
| `flight/1535-a-a-wheel-takes-the-higher-of-collider-and-ground.txt` | invariant | A wheel's ground never follows a collider below the ground that collider is built into: walked off a runway's deck edge and down its bank, the surface it gets steps by no more than the bank's own slope. |
| `flight/1550-a-nose-wheel-yaw-right-turns-right.txt` | invariant | Yaw right (D) on the ground turns the spaceplane's nose right, the same sense as the rudder, on a calm equatorial runway with no weathervane. |
| `flight/1550-b-nose-wheel-yaw-left-turns-left.txt` | invariant | Yaw left (A) on the ground turns the spaceplane's nose left, the same sense as the rudder, on a calm equatorial runway with no weathervane. |
| `flight/1553-a-hard-impact-breaks-the-parts-it-hits.txt` | invariant | With --impact-damage, a hard contact zeroes the struck part that has a law to stop: an engine burning 49984N minutes earlier takes no thrust and drains nothing for the rest of the run, while the capsule that took the same contact stays whole. |
| `flight/1553-b-hard-impact-destroys-the-ship.txt` | invariant | With --impact-destroy, a slam past the threshold retires the vessel, reports the loss with its speed, returns the crew to the roster, and opens the Flight Summary saying the science was not recovered. |
| `flight/1553-c-impact-costs-nothing-by-default.txt` | invariant | With neither impact option set, a 170 m/s contact reports itself and changes nothing else: no part breaks, no vessel is lost, and the held throttle keeps burning. |
| `flight/1553-e-a-lost-hull-drops-the-science-it-carries.txt` | invariant | With both impact options on, a finding recorded by a seated crew member is reported as lost with the hull and does not ride home in that crew member's pockets. |
| `flight/1554-b-authored-cold-engine.txt` | invariant | An engine the ship file left switched off stays cold through a full throttle hold: no thrust, no drain, and the tanks keep every kilogram they spawned with. |
| `flight/1559-a-starved-run-says-the-ground-is-missing.txt` | invariant | A hull falling through a terrain patch whose collider never arrived says so. |
| `flight/1605-a-a-disc-pushes-and-pays-in-a-sky-you-cannot-burn-in.txt` | invariant | On Eve, a propeller pushes the hull and pays for that push in watts: [powerlog]'s net= balances with its new prop= term, the disc spends near its rating while the burn is held, and push and bill stop together when it is not. |
| `flight/1605-b-an-airless-disc-pushes-nothing-and-bills-nothing.txt` | invariant | Over Mun, with the burn held, the propeller arms no push and spends no watts, and the store falls no faster than life support alone. |
| `flight/1605-c-a-disc-on-a-small-store-stops-when-the-store-is-gone.txt` | invariant | On Eve, a propeller with no generator runs the store down to 0.0 Wh and then spends nothing, on the same rows that show it spending, while the EC gate shuts with it. |
| `flight/1619-a-a-loaded-disc-is-drawn-turning.txt` | golden | A painted hull with its disc commanded draws the mesh turning at the shaft's demand, and a hull that stops asking coasts it back to rest. |
| `flight/1639-a-a-bad-ascent-number-refuses-at-boot.txt` | invariant | A malformed --ascent prints the named refusal and exits 1 instead of arming or aborting. |
| `flight/1666-a-hull-dropped-on-the-sea-floats-where-it-comes-down.txt` | invariant | A hull that comes down on the sea under the splash speed floor gets wet, loses nothing, and floats with the sea carrying its weight. |
| `flight/1666-b-splash-past-the-destroy-floor-retires-the-hull.txt` | invariant | A hull that comes down on the sea past the destroy floor is lost to the entry, and the sea never gets a wet row out of it. |
| `flight/1666-c-the-lost-row-books-the-speed-the-sea-killed-the-hull-at.txt` | invariant | A hull the sea destroys closes its flight with one [lost] row naming the vessel, the speed it died at and the crew that came home, and the crew-return line agrees with the row's own count. |
| `flight/1666-d-each-part-clips-its-own-waterline.txt` | invariant | The per-part water rows show each part clipped where that part stands, and the hull row's displaced volume is exactly their sum. |
| `flight/1666-e-a-hull-parked-on-the-sea-stays-put.txt` | invariant | A hull settled on a rotating body's sea holds its latitude: buoyancy opposes effective gravity, so no tangential component is left to slide it toward the equator. |
| `flight/1682-a-held-where-the-ground-has-not-landed.txt` | invariant | A hull arriving over a terrain column with no collider is eased onto the surface instead of plunging through it. |
| `flight/1685-a-every-pad-stands-on-dry-ground.txt` | invariant | Every Kerbin fixture pad a bed stands on is above the sea: [bedpad]'s wet row is dry, or dashed on an orbital site. |
| `flight/1685-b-two-runs-of-one-segment-agree-on-the-fleet-hash.txt` | invariant | RUNS 2 spawns the same hydrazine-burn segment twice and demands the whole output agree line-for-line apart from the run's own timing (run_diffs == 0) -- the [fuelhash] fleet-consumables rows among them, still while idle and moving once the RCS burn drains the tank, the movement pinned so a dead burn cannot pass as determinism. That is the replay leg of M2b's done-when (#1685); the save/load round-trip leg is a deferred companion. A sim-nondeterminism regression reddens this case. The hash's composition rule is pinned separately by test_fleethash, which a run comparison cannot see. |

## crew (43)

| case | kind | pins |
|---|---|---|
| `crew/26-eva-walk.txt` | invariant | WASD walks the kerbal on the surface without tipping it over. |
| `crew/27-eva-jump.txt` | invariant | A jump leaves the ground and lands back on it. |
| `crew/28-eva-rcs.txt` | invariant | Suit RCS thrust draws a puff and clears when the key is released. |
| `crew/29-eva-spawn.txt` | invariant | EVA spawns the roster's lowest-id kerbal holding the capsule's hatch ladder; let go, land, walk. |
| `crew/30-eva-rcs-fuel.txt` | golden | Suit RCS burns suit fuel at the expected rate. |
| `crew/31-eva-orbit.txt` | invariant | A kerbal can EVA in orbit onto the hatch ladder and the suit state is kept. |
| `crew/81-crew-noncapsule.txt` | invariant | A kerbal can only be seated in a capsule, not an arbitrary part. |
| `crew/82-crew-overcapacity.txt` | invariant | A capsule refuses more crew than its capacity. |
| `crew/83-inventory-load.txt` | invariant | A loaded kerbal keeps the items in its pockets. |
| `crew/84-inventory-pocket.txt` | invariant | An item in a suit pocket rides the kerbal and can be taken out. |
| `crew/186-eva-walk-reload.txt` | invariant | A reloaded kerbal walks like a live one; foot friction is rebuilt. |
| `crew/187-eva-jump-padwall.txt` | invariant | A jump into the pad wall ends instead of gliding along the ground forever. |
| `crew/188-eva-yaw-reload.txt` | invariant | A spacewalking kerbal's QE yaw offset survives save/load. |
| `crew/207-crew-roster-named.txt` | invariant | A save carries the roster and each seat names its person by id. |
| `crew/208-crew-roster-unknown.txt` | invariant | A seat naming an unknown roster id is a refused load. |
| `crew/209-crew-roster-spent.txt` | invariant | A pool with more seats than people leaves the extra seats empty. |
| `crew/210-crew-roster-refill.txt` | invariant | Recovering a ship returns its crew to the pad and the next launch can re-seat them. |
| `crew/211-crew-name-clash.txt` | invariant | A ship may not take a kerbal's display name. |
| `crew/212-save-name-clash.txt` | invariant | A save with two ships named alike is refused rather than merged. |
| `crew/215-eva-board-round-trip.txt` | invariant | EVA out and board again leaves exactly one vessel and the suit parked as a seat. |
| `crew/215-eva-free-cam-no-law.txt` | invariant | Free cam over an orbital kerbal leaves it coasting: the suit does not claim to be standing, and nothing brakes the orbit. |
| `crew/215-eva-handoff-no-coast.txt` | invariant | Handing control back from a ladder climber leaves the suit hanging still, not coasting. |
| `crew/224-ui-board-button.txt` | invariant | The part window's Board button returns a walking kerbal to its capsule. |
| `crew/225-startship-kerbal-multidef.txt` | invariant | A kerbal def with more than one part is refused at boot. |
| `crew/226-vab-launch-kerbal-multidef.txt` | invariant | The VAB refuses to launch a multi-part kerbal with a toast. |
| `crew/271-recover-refused-walking.txt` | invariant | Recover is offered for a walking kerbal and refuses without tearing the game down. |
| `crew/394-spent-pool-kerbal-refused.txt` | invariant | A kerbal spawned on a spent pad pool is refused, not minted off the def. |
| `crew/547-walking-kerbal-suit-mass-overflow-refused.txt` | invariant | A saved kerbal whose suit contents add up to more mass than the game can store is refused, not stood up as a NaN-inertia Body. |
| `crew/866-platform-eva-stands.txt` | invariant | EVA on the platform: stand, walk, fall off the edge, and keep flying with RCS. |
| `crew/1073-b-ladder-spawn.txt` | invariant | EVA spawns gripping the hatch ladder and hangs still at the hatch. |
| `crew/1073-c-ladder-climb.txt` | invariant | S climbs down the hatch ladder, release holds, W climbs back up. |
| `crew/1073-d-ladder-letgo.txt` | invariant | G lets go of the hatch ladder; the suit lands and walks. |
| `crew/1073-e-ladder-kick.txt` | invariant | SPACE kicks off the hatch ladder into a stable orbital spacewalk. |
| `crew/1073-f-ladder-save.txt` | invariant | A ladder hang round-trips quicksave/quickload still gripping. |
| `crew/1073-g-ladder-down-compose.txt` | invariant | Climbing down transfers capsule ladder to tank ladder and grounds at the bottom. |
| `crew/1073-h-ladder-up-compose.txt` | invariant | Re-grab from the pad takes the ladder bottom; climbing up transfers tank to capsule and reaches the hatch. |
| `crew/1095-a-regrab-after-descent.txt` | invariant | After walking down a ladder to the ground, G grips and W climbs back up. |
| `crew/1158-d-kerbal-hugs-the-ladder.txt` | golden | A kerbal hanging on a ladder hangs at its own hull width off the rails (~0.26 m), not half a metre out in the air, and holds that offset steadily. |
| `crew/1162-a-hang-on-a-tall-pad-hull-ladder.txt` | invariant | Stepping out onto the top-hatch ladder of a hull taller than the ground release radius keeps the kerbal hanging there: the proximity pass may not park a hull a suit is on (#1162). |
| `crew/1162-b-hang-through-a-ship-switch.txt` | invariant | Flying the hull while a kerbal is left on its ladder keeps the kerbal hanging there: a gripping suit may not go on rails (#1162). |
| `crew/1162-c-rails-warp-refused-while-a-suit-hangs.txt` | invariant | Asking for rails warp while a kerbal hangs on a ladder is refused, and the refusal says "on a ladder" (#1162). |
| `crew/1162-d-remove-a-hull-a-suit-hangs-on-refused.txt` | invariant | Clicking remove on a hull that a kerbal is hanging on is refused and the kerbal keeps hanging (#1162). |
| `crew/1162-e-load-a-save-that-parked-the-hull-under-a-hanging-suit.txt` | invariant | Loading a save that parks a hull its kerbal is gripping keeps that hull in the world and the grip alive (#1162). |

## science (32)

| case | kind | pins |
|---|---|---|
| `science/104-science-experiment.txt` | golden | Running an experiment records a finding and its value. |
| `science/105-science-recover-load.txt` | golden | A recovered finding survives save/load in the career log. |
| `science/111-research-lab.txt` | invariant | The Research Lab shows the science log and score. |
| `science/116-science-landed.txt` | golden | A landed barometer reading scores the landed situation. |
| `science/117-materials-pod.txt` | golden | The materials pod holds several findings before they are couriered. |
| `science/118-materials-pod-dance.txt` | golden | Pod study, EVA take/store and recover score the sample. |
| `science/119-courier-two-findings.txt` | golden | One finding is couriered home and scores; one left on the walker does not. |
| `science/120-barometer.txt` | golden | A low-orbit barometer run records and recovers the low-orbit value. |
| `science/121-barometer-landed.txt` | golden | A landed barometer run scores the landed value. |
| `science/122-barometer-flying-low.txt` | golden | A flying-low barometer run scores the flying-low value. |
| `science/123-barometer-flying-high.txt` | golden | A flying-high barometer run scores the flying-high value. |
| `science/124-science-star-orbit.txt` | golden | A star-orbit experiment scores the space-high situation. |
| `science/125-jool-shell-vacuum.txt` | golden | A Jool-shell experiment classifies the vacuum situation. |
| `science/126-duna-flying-high.txt` | golden | A Duna flying-high run classifies the high band. |
| `science/127-phobos-inertial-orbit.txt` | golden | A Phobos inertial orbit classifies as low orbit. |
| `science/273-courier-pairs-across-the-fleet.txt` | golden | A courier pairs with the instrument beside it, not the fleet's first. |
| `science/284-seat-experiment-names-the-sitter.txt` | invariant | A per-seat Experiment button names the crew member who ran it. |
| `science/285-suit-experiment-from-the-walker.txt` | invariant | A walking kerbal's suit window runs its own experiment. |
| `science/665-barometer-records-its-reading.txt` | invariant | A barometer run carries the pressure it read: on the part window, in the run log and again at recovery. |
| `science/667-thermometer-instrument.txt` | invariant | A thermometer part shows the air temperature in its window and records it with its finding. |
| `science/724-the-air-under-a-hull-follows-the-ground-it-stands-on.txt` | invariant | Where a world authors an air-follow knob, the air at a hull is the profile's own temperature moved toward the ground's by exactly the knob times the weight the column itself supplies; where a world authors none, the air keeps the profile even beside a ground hundreds of kelvin away. |
| `science/724-the-ground-prices-a-swing-when-a-source-or-a-rule-does.txt` | invariant | A world's dossier carries its SWING -- the ground's coldest and hottest ends, the one knob that ties them, and the temperature they swing around -- and beside them the words saying where the knob came from: fitted from a stated pair, stated as having no range, borrowed by analogy, or a DEFAULT of ours. The two ends are not two free numbers: one knob forces both from the anchor, which is what makes this row arithmetic a test can check rather than two figures to eyeball. |
| `science/727-solar-log-dashes-what-a-world-does-not-state.txt` | invariant | On Belts -- a world in the wind playground, which the file gives an atmosphere and no facts at all -- --solar-log still reads the star, and prints a DASH rather than a zero for the albedo, the black-body column, the ground, the swing, the lag and the air, because nothing in this system states any of them for it. |
| `science/727-solar-log-weighs-the-star-against-the-ground.txt` | invariant | --solar-log reads the star and the authored ground off the same row, and its black-body column is the law in src/solar.h, not a decoration. |
| `science/735-the-shipped-world-prices-its-sunshine.txt` | invariant | The system the player actually flies answers the sun for every body that has a surface: each prints the light at its orbit, its Bond albedo with the words saying where that albedo came from, and the airless mean the two imply; the rows are one arithmetic rather than three printings; every swing names the rule that priced it; and no world is left without one -- a banded world's swing is its 1 bar level's, and the atlas uses a different word to say so. |
| `science/744-solar-log-dashes-what-a-railed-hull-stopped-measuring.txt` | invariant | --solar-log prints numbered air_T / prof_T / w / follow for a hull standing live in Kerbin's air and dashes all four once a warp freezes it on rails, while underfoot_T keeps its number and keeps swinging and the file's own swing column keeps the single number it read off the world. |
| `science/801-an-estimated-ground-anchor-says-it-estimated.txt` | invariant | The dossier names the rung behind a world's ground anchor -- DERIVED: sun + albedo when nothing states one, the file's own words when a mean was solved from a stated range, nothing when a source states it -- and --solar-log carries the same words as underfoot_src beside the kelvin they describe. |
| `science/829-a-lagged-worlds-air-follows-the-ground-the-map-paints.txt` | invariant | On a world that authored a ground phase lag, the flight log's underfoot kelvin is the lagged ground -- the one the surface map paints -- and the air a hull flies through couples to that same number rather than to this instant's cosine. |
| `science/829-b-world-nobody-gave-a-lag-still-answers-this-instant.txt` | invariant | A world with no phase lag authored answers its ground from this instant's cosine to the last printed digit, in the flight log and in the air under a hull alike, so making the lagged readers agree is a branch and not a change to every world. |
| `science/830-the-dossier-carries-the-lag-beside-the-swing-it-modifies.txt` | invariant | A world the shipped catalogue gives a ground phase lag says so in the same block as the swing it bends -- the knob in radians of phase, how far past its sun its hottest ground can sit, and the measured solar day that converts the two -- while the swing itself stays the law's two ends, so the identity that ties those ends still closes, AND the block prints what the lag leaves: an equator-at-equinox pair strictly inside the law's ends and narrowing as the knob grows. |
| `science/840-a-lagged-summit-prices-the-forcing-its-own-world-wears.txt` | invariant | On a world that authors both a phase lag and a height term, the atlas's summit row is the temperature pair that world's sea-level equator actually wears at that epoch, moved down by the lapse -- not the law's two ends moved down, which on AltoFrio read 97.2 to 319.9 K against a Surface Map painting 99.19 to 316.53: a summit colder than the coldest pixel and hotter than the hottest one. |
| `science/1356-b-the-sun-stands-on-the-horizon-when-the-clock-says-so-twenty-six-years-in.txt` | invariant | Twenty-six years into a saved game, the home world's sun is on the horizon at the civil clock time its own dossier implies, so a clock day that is not the solar day cannot come back without a case noticing. |

## vab (57)

| case | kind | pins |
|---|---|---|
| `vab/25-part-pick.txt` | invariant | RMB in flight opens the part window for the part under the cursor. |
| `vab/52-vab-launch.txt` | invariant | LAUNCH from the VAB places the build on the pad. |
| `vab/56-vab-root-place.txt` | invariant | Clicking the palette then the 3D area roots a part in an empty build. |
| `vab/57-vab-launch-orbit.txt` | invariant | The start-bed dropdown launches the build on an orbit bed. |
| `vab/58-vab-launch-body.txt` | invariant | The body and start-bed dropdowns choose where the build launches. |
| `vab/59-vab-load.txt` | invariant | Load replaces the whole build rather than merging into it. |
| `vab/60-vab-close.txt` | invariant | Back to game parks and restores the camera to its exact flight distance. |
| `vab/77-vab-detach-lone.txt` | invariant | Detaching a leaf by a real pick removes it from the build. |
| `vab/78-vab-detach-asm.txt` | invariant | Detaching a subtree root stashes it and launches only what remains. |
| `vab/132-vab-save-rename.txt` | invariant | Save-as renames the ship identity in the file and on reload. |
| `vab/164-vab-pad-occupied.txt` | invariant | A launch onto an occupied pad asks before placing a second ship. |
| `vab/165-vab-pad-neighbour-clear.txt` | invariant | Occupancy is per pad: a ship on the KSC runway does not block the main port. |
| `vab/183-vab-launch-no-ship.txt` | invariant | Launching from a shipless VAB does not sample NaN terrain. |
| `vab/184-vab-pad-launch-no-ship.txt` | invariant | A pad launch from a shipless VAB survives the first frame. |
| `vab/190-startship-bad-site.txt` | invariant | A bad --startship site fails at boot and lists the body's pads. |
| `vab/191-startship-site-on-orbit.txt` | invariant | A pad id on an orbit bed is refused at boot. |
| `vab/192-newgame-exhaust-clamp.txt` | golden | The New Game sheet clamps a seeded exhaust scale into its band. |
| `vab/233-vab-seat-assign.txt` | invariant | Naming a VAB seat flies that person and turns auto-fill off. |
| `vab/234-vab-seat-partial.txt` | invariant | Naming one seat leaves the other seats empty. |
| `vab/235-vab-seat-autofill.txt` | invariant | With no names, every seat is auto-filled from the pad. |
| `vab/236-vab-seat-full.txt` | invariant | Seats filled out of pad order land where the player put them. |
| `vab/238-vab-seat-emptied.txt` | invariant | Choosing Empty for a seat keeps auto-fill from filling it. |
| `vab/239-vab-seat-detached.txt` | invariant | Detaching a named capsule drops its plan and falls back to the pad line. |
| `vab/240-vab-seat-detached-two.txt` | invariant | Detaching one of two named capsules keeps the other's plan. |
| `vab/245-load-resolves-engine-shroud.txt` | invariant | A loaded engine resolves its shroud like a spawned one. |
| `vab/246-vab-launch-fuel-cycle.txt` | invariant | A fuel-link loop makes LAUNCH refuse with a toast, not abort. |
| `vab/247-vab-link-loop-refused.txt` | invariant | A fuel-link click that closes a loop is refused where it is made. |
| `vab/256-vab-link-parent.txt` | invariant | A part parented to a fuel link is refused by the parser. |
| `vab/278-vab-click-places.txt` | invariant | A synthetic click places a part in the VAB. |
| `vab/279-vab-click-through-window.txt` | invariant | A click inside a VAB window does not place a part through it. |
| `vab/283-tall-part-window-stays-on-screen.txt` | invariant | A tall part window re-fits so its lower rows stay on screen. |
| `vab/286-part-window-grows-for-late-rows.txt` | invariant | A part window grows when rows appear after it opened. |
| `vab/287-inventory-drop-row-addressable.txt` | invariant | Each inventory row's Drop button has a distinct addressable label. |
| `vab/288-vab-launch-site-by-name.txt` | invariant | The VAB site dropdown launches on the named pad. |
| `vab/306-vab-part-window-resources.txt` | invariant | A tank's part window reports the resources it carries. |
| `vab/307-vab-clear.txt` | invariant | Clear asks first, empties the workspace, then refuses when already empty. |
| `vab/308-vab-dev-vehicles.txt` | invariant | Dev vehicles appear in the Load picker, below the fold until scrolled. |
| `vab/817-b-startship-alt-on-a-pad-bed.txt` | invariant | alt= on a bed that has no altitude of its own is refused at boot, by name, instead of being ignored. |
| `vab/817-c-startship-alt-with-no-air-there.txt` | invariant | Asking a load-keyed bed to fly above the air is refused at boot with the body and the height named -- not an abort. |
| `vab/817-d-startship-alt-under-the-relief.txt` | invariant | Asking a circular bed under a body's mountains is refused at boot instead of spawning a hull that flies through the ground. |
| `vab/817-e-startship-alt-outside-the-shell.txt` | invariant | An altitude past the body's near-body shell is refused, by a bed that reads the air, with the shell's height printed instead of placing the bed in another frame. |
| `vab/818-b-startship-alt-outside-the-sphere-of-influence.txt` | invariant | An altitude past the body's sphere of influence is refused by name, with the SOI's height printed, instead of placing a hull whose speed comes from another body's gravity. |
| `vab/1047-a-part-window-placement-steps.txt` | invariant | A part's window moves the part, at the step it says, and leaves its neighbours alone. |
| `vab/1073-a-ladder-click-places.txt` | invariant | A ladder armed from the palette surface-places on a tank click and launches with the ship. |
| `vab/1078-a-small-ladders-click-place.txt` | invariant | A 0.5 m ladder armed from the palette surface-places on a tank click and launches with the ship. |
| `vab/1108-a-vab-hull-lift-row-says-what-the-air-sees.txt` | invariant | The VAB loads two_hulls and prints "hulls 1 of 2 lift" -- one opted-in hull priced, the other shadowed -- with the hull CLa equal to the airframe's, and the pair diverging. |
| `vab/1120-a-catalog-rcs-rating-needs-authored-bells.txt` | invariant | A parts catalog that rates RCS without authoring bells is refused at boot and named, instead of booting a hull that thrusts six ways from its CoM. |
| `vab/1133-a-vab-polar-pad-in-the-dropdown.txt` | invariant | The VAB site dropdown offers the polar pad and launches on it. |
| `vab/1151-c-a-flipped-port-becomes-a-dock-on-launch.txt` | invariant | Flipping which stack end mates turns a port-on-port stack into a dock the hull can split along, and the card names the half that leaves. |
| `vab/1151-d-a-port-armed-over-a-port-turns-itself-over.txt` | invariant | A click aimed at a stack node puts the armed part on that node, and a docking port armed over another port takes the other end on its own until Z says otherwise. |
| `vab/1170-cylinder-capsule-root-place.txt` | invariant | The palette offers the flat-nosed 2 m capsule under a label the cone's does not shadow, and a one-part hull rooted on it loads and flies at the catalog's mass. |
| `vab/1229-a-fitted-ortho-views.txt` | invariant | Keys 5-0 in the VAB give six fitted orthographic views, each sized by the hull's real mesh box. |
| `vab/1229-b-ortho-exit-leaves-no-behind.txt` | invariant | Leaving the VAB from a fitted ortho view pops to Flight without the leaked ortho box aborting DrawOcean. |
| `vab/1520-a-startship-pad-heading-yaws-the-hull.txt` | invariant | pad,heading=DEG turns a parked hull off the heading its site authors. |
| `vab/1520-b-startship-pad-bed-refuses-a-flying-state.txt` | invariant | a pad bed that takes heading= still refuses aoa= at boot, by name, and never launches. |
| `vab/1551-a-the-parts-list-says-what-a-part-does.txt` | invariant | The VAB palette states what each part does, and reads the two gears differently. |
| `vab/1551-b-the-parts-list-keeps-its-rows-at-a-scaled-dpi.txt` | invariant | With ui_scale 1.5 in settings.json and a large font, the VAB palette draws its tag column and keeps the block under its list inside the frame. |

## save (67)

| case | kind | pins |
|---|---|---|
| `save/53-save.txt` | invariant | The Save window writes the post-burn state to a named slot. |
| `save/54-save-load.txt` | invariant | A saved ship loads back with the same parts and orbit. |
| `save/55-engine-shroud.txt` | invariant | A loaded engine resolves the shroud its def asks for. |
| `save/64-reload.txt` | invariant | The Save/Load sheet's Load button restores the staged slot. |
| `save/65-reload-refused.txt` | invariant | A reload of a missing or bad slot is refused and the running game survives. |
| `save/115-quicksave.txt` | invariant | Quicksave writes the current state and reloads it. |
| `save/128-boot-load-shipless.txt` | invariant | Boot --load of a shipless save lands on the hub, not the title. |
| `save/129-reload-shipless.txt` | invariant | An in-game reload of a shipless save moves to the hub. |
| `save/130-reload-refused-shipless.txt` | invariant | A refused same-system shipless reload leaves the old game intact. |
| `save/131-boot-load-shipless-cross.txt` | invariant | A cross-system shipless save loads onto the new system's hub. |
| `save/133-reload-refused-science.txt` | invariant | A refused reload does not clobber the running career's science. |
| `save/170-title-load-last-save.txt` | invariant | Load last save picks the most recently written save, not the newest game. |
| `save/171-title-no-save-no-resume.txt` | invariant | With no saves, the title offers no Load last save button. |
| `save/172-reload-refused-bad-format.txt` | invariant | A save declaring another format is refused loudly, not half-parsed. |
| `save/181-resave-round-trip.txt` | invariant | A save/load round trip preserves every field the writer emits. |
| `save/213-load-no-active-ship.txt` | invariant | A save without active_ship picks a vessel deterministically. |
| `save/214-load-active-ship-unknown-slug.txt` | invariant | A save naming a missing active ship is refused. |
| `save/216-load-crew-bad-def.txt` | invariant | A seat whose part is not a capsule is refused at load. |
| `save/217-load-crew-kerbal-cargo.txt` | invariant | A kerbal stowed as cargo in a seat's pocket is refused. |
| `save/218-load-crew-dup-profile.txt` | invariant | Two seats naming one roster id are refused. |
| `save/219-load-deep-containment.txt` | invariant | A containment tree past the depth cap is refused, not asserted. |
| `save/220-load-crew-multidef.txt` | invariant | A crew def that builds several parts is refused. |
| `save/221-load-item-seats.txt` | invariant | A seats array on an inventory item is refused. |
| `save/222-load-crew-top-seats.txt` | invariant | A seats array at a crew entry's top level is refused. |
| `save/223-load-crew-pocket.txt` | invariant | A seated kerbal's pocket tank contributes its mass. |
| `save/227-load-crew-capsule-def.txt` | invariant | A one-part non-kerbal def named as crew is refused. |
| `save/228-crew-pool-load.txt` | invariant | A save's pad cast is rebuilt as written, with no fallback mint. |
| `save/229-crew-pool-badpart.txt` | invariant | A crew-pool entry naming a non-person is refused and the running cast survives. |
| `save/230-crew-pool-dup.txt` | invariant | A roster id worn by both a seat and a pool suit is refused. |
| `save/231-new-game-crew-pool.txt` | invariant | New Game re-mints the pad cast in the new system, and a launch fills named seats from it. |
| `save/232-crew-pool-roster-rollback.txt` | invariant | A refused load rolls the roster back with the fleet. |
| `save/259-focus-list-seeded-once-across-systems.txt` | invariant | A cross-system boot seeds the focus list once, not twice. |
| `save/260-new-game-mints-its-own-game-dir.txt` | invariant | A New Game mints its own saves/ directory. |
| `save/261-refused-load-restores-clock.txt` | invariant | A refused load does not move the running game's clock. |
| `save/262-refuse-dangling-body-before-switch.txt` | invariant | A cross-system save naming a missing body refuses before the switch. |
| `save/263-refuse-dangling-pose-body.txt` | invariant | A same-system ship naming a missing body refuses instead of reloading at home. |
| `save/264-refuse-bad-building-before-switch.txt` | invariant | A system whose buildings cannot be placed is refused before the switch. |
| `save/266-save-leaves-no-temp-files.txt` | invariant | Saving leaves no .tmp files behind; each write is renamed into place. |
| `save/267-dock-intent-survives-save-load.txt` | invariant | A docking intent survives save/load. |
| `save/268-cross-system-unknown-roster-refuses-before-switch.txt` | invariant | A cross-system load with an unknown roster id refuses before the switch. |
| `save/269-cross-system-save-carries-its-own-roster.txt` | invariant | A cross-system save is validated against its own roster. |
| `save/304-load-from-the-save-load-sheet.txt` | invariant | The Save/Load sheet defers the load to the next frame and it succeeds. |
| `save/305-cross-system-deep-containment-refuses-before-switch.txt` | invariant | A cross-system deep containment failure refuses before the switch. |
| `save/314-save-game.txt` | invariant | The Save window mints a game directory and writes into it. |
| `save/315-cross-system-seat-on-non-capsule-refuses-before-switch.txt` | invariant | A cross-system seat-rule violation refuses before the switch. |
| `save/316-load-active-ship-none.txt` | invariant | An empty active_ship means no vessel is flown; an absent key means pick one. |
| `save/317-recover-leaves-nothing-flown.txt` | invariant | The writer records an empty active_ship after the last vessel is recovered. |
| `save/318-reload-refused-active-ship.txt` | invariant | An in-game reload with a bad active_ship refuses and the game survives. |
| `save/319-deep-tree-rolls-back-roster.txt` | invariant | A build-time refusal after a roster swap restores the running roster. |
| `save/380-saved-part-mass-is-ignored.txt` | invariant | A save's own per-part mass cannot outweigh the parts catalog. |
| `save/381-saved-virtual-part-refused.txt` | invariant | A save that names a virtual part (a fuel_link) as a body is refused, not built. |
| `save/394-unprofiled-seat-refused.txt` | invariant | A save whose seat names no roster entry is refused, not rebuilt nameless. |
| `save/456-saved-parent-shape-drift-refused.txt` | invariant | A save is also refused when the part that MOVED is the parent a pose was solved against, not the child holding the pose. |
| `save/456-saved-part-geometry-drift-refused.txt` | invariant | A save whose recorded part geometry no longer matches the parts file is refused, not rebuilt reshaped. |
| `save/518-a-saved-stage-counter-past-the-top-refused.txt` | invariant | A save whose stage counter sits past the ladder's top is refused, not loaded as a hull whose stage readout starts past the end. |
| `save/547-saved-ship-mass-overflow-refused.txt` | invariant | A save whose parts add up to more mass than the game can store is refused, not loaded as a NaN-inertia ship. |
| `save/582-saved-ship-pose-spread-refused.txt` | invariant | A save whose parts sit so far apart that the game cannot form their inertia is refused, not loaded as a NaN-inertia ship. |
| `save/612-ask-survives-a-round-trip.txt` | invariant | A saved Guidance ask loads back into the game and is written out again. |
| `save/867-cross-system-bubble-load.txt` | invariant | A save with a ship in a building's bubble loads from the title across systems. |
| `save/1102-a-new-game-leaves-no-dir.txt` | invariant | A New Game that never saves leaves no directory under saves/. |
| `save/1124-a-saved-rcs-pointing-dial-refused.txt` | invariant | A save whose RCS pointing dial sits outside 0..1 is refused, not loaded as a hull that claims to steer with more than its ring. |
| `save/1124-b-saved-seam-rcs-pointing-dial-refused.txt` | invariant | A dock seam carrying an out-of-range RCS pointing dial is refused with the seam named, not loaded into the hull that will leave when the seam is cut. |
| `save/1305-c-stowed-gear-survives-save-load.txt` | golden | A hull that flew with its gear stowed loads back stowed: the save carries the latch, the loaded hull's silhouette has no wheels in it, and pressing G brings them back. |
| `save/1553-d-the-impact-options-ride-the-save.txt` | invariant | Ticking both impact options on the New Game sheet starts a career with them, writes them into the save file, and restores them when that save is loaded. |
| `save/1554-c-engine-switch-survives-save-load.txt` | invariant | An engine switched off in flight is still off after a quicksave and a quickload: the save file names the switch and the loaded hull still refuses to push. |
| `save/1642-a-held-terrain-build-dies-with-its-system.txt` | invariant | A held root build is dropped when the run switches systems, not posted for a dead body. |
| `save/1789-a-quicksave-quickload-restores-the-saved-fuel-hash.txt` | golden | A mid-flight quicksave then quickload lands the fleet-consumables hash back on the value it held at the save -- pinned below -- after a second RCS burn moved the live fuel off it, so a load that kept the live fuel or zero-filled it reddens the pin (#1789; the save/load leg of the fuel slice's round trip, companion to flight/1685-b's replay leg). |

## ui (102)

| case | kind | pins |
|---|---|---|
| `ui/61-title-boot.txt` | canary | A shipless boot lands on the title with a backdrop. |
| `ui/62-title-newgame.txt` | invariant | New Game from the title opens the hub. |
| `ui/66-quit-title.txt` | invariant | Flight, hub, Return to title asks and lands on the title. |
| `ui/67-vab-quit-title.txt` | invariant | VAB, hub, Return to title asks and lands on the title. |
| `ui/68-tracking-quit-title.txt` | invariant | Tracking, hub, Return to title asks and lands on the title. |
| `ui/69-tracking-back.txt` | invariant | Back to Space Center from Tracking pops to the hub. |
| `ui/70-spacecenter-back.txt` | invariant | The hub's back route leaves the game in a clean state. |
| `ui/71-tracking-esc-back.txt` | invariant | ESC pops the Tracking Station to the hub. |
| `ui/72-tab-reset-scene-entry.txt` | invariant | TAB hides the windows and the scene-entry state resets. |
| `ui/73-esc-scene-pop.txt` | invariant | ESC pops the current scene to the one below. |
| `ui/74-esc-vab-back.txt` | invariant | ESC in the VAB returns to the hub. |
| `ui/75-scene-switch-keys.txt` | invariant | The Go-to-scene slots, bound to 1/2/3/4, switch scenes. |
| `ui/76-scene-switch-title-denied.txt` | invariant | The scene-jump slots, even bound to digits, are denied on the title screen. |
| `ui/78-save-selection-follows-the-row.txt` | invariant | Picking a slot and then saving another slot that sorts above it still loads the picked slot. |
| `ui/85-title-boot-full.txt` | canary | The full solar system boots to the title with a backdrop. |
| `ui/86-exit-midstream-full.txt` | canary | The game exits cleanly mid-stream on the full system. |
| `ui/87-switch-system.txt` | invariant | A New Game system picker switches systems and mints the game. |
| `ui/88-switch-save-load.txt` | invariant | A save from another system loads and switches. |
| `ui/89-switch-save-bad-system.txt` | invariant | A save naming an unknown system is refused. |
| `ui/90-load-fail-before-system-switch.txt` | invariant | A cross-system save that cannot be built leaves the running career intact. |
| `ui/91-boot-load-cross-system.txt` | invariant | Boot --load from another system switches and lands in flight. |
| `ui/92-title-load-spin.txt` | invariant | Loading a railed save from the title spins the surface correctly. |
| `ui/93-title-load-spin-t0.txt` | invariant | The same load at t0 spins the surface correctly. |
| `ui/94-boot-load-nonhome.txt` | invariant | Boot --load of a non-home-body ship lands in the right frame. |
| `ui/109-surfmap-body-switch.txt` | invariant | The Surface Map's body pin does not survive into a system that lacks it. |
| `ui/110-esc-spacecenter-noop.txt` | invariant | ESC on the hub is a no-op, not a pop to the title. |
| `ui/112-research-esc-back.txt` | invariant | ESC in the Research Lab returns to the hub. |
| `ui/134-ui-click-new-game.txt` | invariant | Clicking New Game then Start through imgui starts a game. |
| `ui/135-ui-click-scene-nav.txt` | invariant | The scene-nav buttons are clickable and switch scenes. |
| `ui/162-remove-dropped-stage.txt` | invariant | The Ship List's x removes a dropped stage's debris. |
| `ui/166-question-stay.txt` | invariant | The question card's Stay answer dismisses it and keeps the game. |
| `ui/167-question-return.txt` | invariant | The question card's affirmative answer routes on the answer frame. |
| `ui/168-question-quit.txt` | invariant | Quit game from a live game asks first. |
| `ui/169-question-quit-title-free.txt` | invariant | Quit game on the title quits in one click. |
| `ui/173-question-modal.txt` | invariant | The question card is modal: a click behind it does nothing. |
| `ui/174-autopilot-keys.txt` | invariant | Z and B toggle prograde and retrograde slew exclusively. |
| `ui/182-question-modal-esc-twice.txt` | invariant | Two ESCs in one batch answer the card once without a crash. |
| `ui/185-midpass-ship-switch.txt` | invariant | A ship switch inside the imgui pass aliases the new vessel safely. |
| `ui/241-target-selection-survives-reshuffle.txt` | invariant | Target selection is an identity and survives a fleet reshuffle. |
| `ui/242-porkchop-plan-survives-reshuffle.txt` | invariant | An armed porkchop plan survives deleting a different ship. |
| `ui/257-remove-ship-with-no-active-vessel.txt` | invariant | Removing a non-active vessel when none is flown does not crash. |
| `ui/275-ui-type-game-name.txt` | invariant | Typing a game name through the widget runs the field's own validation. |
| `ui/276-ui-type-illegal-game-name.txt` | invariant | An illegal game name keeps the sheet open and starts nothing. |
| `ui/277-save-slot-through-the-window.txt` | invariant | The Save/Load window's Save button writes the typed slot. |
| `ui/344-staff-lounge.txt` | invariant | The Staff Lounge opens from the hub, reports where each staff member is, and returns. |
| `ui/345-quit-title-stops-warp.txt` | invariant | Quitting to the title drops the flight's warp, so the title screen is not simulating. |
| `ui/424-autopilot-window-click.txt` | invariant | Clicking a mode in the Autopilot window engages the slew, another mode replaces it, and clicking it again releases it. |
| `ui/492-part-window-trim.txt` | invariant | Clicking one elevator's Trim slider moves that elevator only: the pair that sat at -12.0/+12.0 with the stick free splits, and the airframe trims to a lower angle of attack. |
| `ui/601-readout-rows-are-readable.txt` | golden | --ui-list dumps the readout rows with the values they print. |
| `ui/612-guidance-window-ascent.txt` | invariant | The Guidance window's fields and Go button arm an ascent the ship then flies. |
| `ui/612-guidance-window-cancel.txt` | invariant | Cancel stops an ascent mission steering the hull and hands SAS back. |
| `ui/612-guidance-window-types.txt` | invariant | The type combo gates Go per law and swaps its section out, and the shared Cancel still stops a mission seen from another type. |
| `ui/644-part-card-shows-what-a-part-costs-the-pool.txt` | golden | A part's own flight window prints its electrical terms: the pod's 225 W commanding and 600 W constant, the RTG's +297 W generated -- three rows, no others. |
| `ui/644-vab-prints-what-the-assembly-costs-the-pool.txt` | golden | The VAB prints the assembly's electrical balance -- 297 W generated, 600 W constant, 12000 Wh stored, 2475 W of rated drum draw -- says it drains at rest and that its drums outrun its generator, and puts 2250 W on the big wheel block's own card. |
| `ui/649-systems-window-switches-a-group-off.txt` | golden | The Systems window is listed in the Windows panel and prints the EC balance, and its Reaction wheels checkbox drops the live authority in --steering-log from 4950 N m to 0 while the row still quotes the 4950 N m the switch gives up. |
| `ui/659-paused-hull-still-has-its-balance.txt` | golden | a paused Systems window shows this hull's real power balance, not a tick that never ran. |
| `ui/734-wing-card-holds-its-numbers.txt` | invariant | The part window's flow row and watts row publish on an instrument's 2 Hz cadence rather than every frame, EACH OPEN CARD ON ITS OWN -- eleven reads a tenth of a second apart see a couple of different figures, not eleven -- while the model behind them keeps logging every substep, and each published pair is the worst-loaded FRAME of its window, so q, Mach and the watts the player reads belong to one instant rather than to three different moments. |
| `ui/741-the-debug-clock-solar-row-is-wired-to-the-sun-the-sim-uses.txt` | invariant | The debug window's solar clock row is readable, its value is the sim clock's own, and the rate at which it walks is the day length the atlas prints for the home world -- so the one UI readout that reads the sun cannot be rewired to a different sun, a different day, or nothing at all without a test noticing. |
| `ui/748-hold-the-job-runner-and-read-a-window-mid-bake.txt` | invariant | --hold-jobs keeps a posted surface-map bake unpublished, so a --ui-list inside the span reads the window mid-sweep: the cursor line dashes its ground number as (rebaking) instead of quoting a number for the body it just switched to, and the number lands after the release. |
| `ui/768-systems-window-shuts-the-nozzles.txt` | golden | The Systems window's Thrust vectoring checkbox drops the live gimballed rating in --steering-log from 108843 N m to 0 while the window keeps printing 108843 N m beside the now-off switch, and says nothing about the engines being gone. |
| `ui/873-d-pick-the-station-in-the-target-window.txt` | invariant | A station row in the Target combo selects it and the planner solves for it. |
| `ui/885-orbital-map-legend-fits-one-line.txt` | invariant | The orbital map's eight legend entries draw on one line, inside the window, at the default window size. |
| `ui/886-the-atlas-lists-every-station.txt` | invariant | The System Atlas lists every station as its own row under the body it belongs to, and says on the body row that it has one, so a player who wants to visit a station can find out that it exists and where it is. |
| `ui/896-charging-hull-dashes-its-hours.txt` | invariant | A hull that generates more than it draws prints Aboard: - instead of an hours figure. |
| `ui/1009-b-stage-dump-of-the-vab-build.txt` | invariant | --stage-dump reads the VAB build and agrees with the shipped file it loaded. |
| `ui/1010-c-staging-checker-flags-the-vabs-own-build.txt` | invariant | The staging checker runs on the VAB build and names the same two faults there. |
| `ui/1012-b-auto-stage-numbers-the-vabs-own-build.txt` | invariant | The Staging window's Auto-stage button renumbers the VAB build so the checker goes quiet. |
| `ui/1013-a-undo-takes-a-bulk-renumber-back.txt` | invariant | The Staging window's Undo button reverses an auto-stage, label for label. |
| `ui/1020-a-auto-stage-keeps-an-authored-asparagus-sequence.txt` | invariant | Auto-stage on heavy_asp agrees with the authored ladder and moves no label. |
| `ui/1020-b-auto-stage-numbers-a-fresh-asparagus-stack.txt` | invariant | Auto-stage numbers a placed, un-numbered asparagus stack: the booster ring on one press, the core's cut a press below it, and the checker left nothing to say. |
| `ui/1022-a-the-staging-window-is-a-ladder-of-labels.txt` | invariant | The Staging window lists the labels the build carries in rocket order and the parts that answer at each, and the cost table is its own window. |
| `ui/1022-b-a-step-button-moves-a-part-one-rung.txt` | invariant | A Staging-window step button moves one part exactly one label, and Undo takes a run of steps back as one edit. |
| `ui/1022-c-a-rung-shift-moves-everything-on-the-label.txt` | invariant | The ladder's rung buttons step every part carrying a label by one (no-op at the floor), and Undo takes the whole rung back as one edit. |
| `ui/1027-a-auto-stage-says-one-short-line-and-logs-its-detail.txt` | invariant | Auto-stage toasts one short line per outcome and logs its technical detail instead of painting it. |
| `ui/1031-a-fuel-link-staging-sequences-an-unnumbered-asparagus-stack.txt` | invariant | With Fuel link staging on, Auto-stage sequences the chained boosters one press apart instead of dropping the ring at once. |
| `ui/1035-a-stage-from-scratch-rebuilds-a-hand-numbered-hull.txt` | invariant | With "Stage from scratch" ticked, Auto-stage ignores the numbers on heavy_asp and rebuilds the ladder from the part tree. |
| `ui/1035-b-undo-takes-a-from-scratch-rebuild-back.txt` | invariant | After "Stage from scratch" + Auto-stage on heavy_asp, Undo staging restores the authored ladder. |
| `ui/1090-a-hull-card-form-row.txt` | invariant | Body part cards print the merged aero block -- credit row, hull flow row, watts row -- at cadence; the hull flow row agrees across the ship's body cards; the upwind capsule reads a real area and cd; no surface AoA row on body cards. |
| `ui/1115-a-part-card-dashes-in-vacuum.txt` | invariant | Above the air, a body card prints the dashed trio and a surface card the dashed pair -- exact spellings, same row counts as the live blocks, and a never-billed peak that still answers 0.0 W. |
| `ui/1207-jet-card-says-why-it-makes-what-it-makes.txt` | invariant | Click the skiff's engine in flight and the engine answers for itself: 2.40 kN of push, 0.021 kg/s of fuel, 3.7 kg/s of air, a 700 m/s wake, bound by its own nozzle -- and beside it the mouth that number is metered against, 0.02 m2 authored with 0% of it reaching the flow, because the pod and tank stand in front of it. The card's static lines say the two facts a builder chooses a jet on: the mouth is 10% of the part's own 0.20 m2 disc, and its thrust falls to nothing at 700 m/s. |
| `ui/1249-a-the-target-combo-can-clear-back-to-no-target.txt` | invariant | Clicking the none row in the Target combo clears the selection, and the transfer solves stop. |
| `ui/1282-a-the-target-combo-says-which-rows-are-runways.txt` | invariant | Ground rows in the Target combo read [runway] or [pad]; the plain name still selects. |
| `ui/1294-a-the-atlas-names-every-strip-and-which-way-it-points.txt` | invariant | The System Atlas lists every ground site under its body, and a runway's dossier gives the bearing the hull really spawns at plus the wind split along and across its deck. |
| `ui/1300-a-title-and-hub-name-the-world-behind-them.txt` | invariant | The title menu and the Space Center menu each print the body their backdrop camera stands over, in a gray line under the version string. |
| `ui/1300-b-the-title-footer-names-whatever-body-the-title-picked.txt` | invariant | With no --title-body, the parenthesised line on the title menu names the body the backdrop camera was parked on, whatever the random pick turned out to be. |
| `ui/1329-a-the-body-dossier-ranks-its-strips-worst-across-first.txt` | invariant | The System Atlas body dossier lists every strip on that body ranked worst-across-the-deck first, and each row carries the same wind pair as that strip's own site row. |
| `ui/1329-b-a-strip-on-a-world-with-no-air-dashes-its-wind.txt` | invariant | The System Atlas dashes a windless body's strip in both its dossier and the body's ranked strip list, while keeping the deck figures it does know, and prints no strip rows for a pad. |
| `ui/1334-a-the-show-checkboxes-filter-the-list-and-the-dump-together.txt` | invariant | The Atlas window's four Show: checkboxes filter the same row classes for the window and for --atlas-dump: hidden classes lose their rows, their body-dossier section and (for moons) their whole subtree, while body rows keep their honest stations=/sites= counts. |
| `ui/1334-b-atlas-hide-hides-rows-not-facts-and-keeps-the-counts-honest.txt` | invariant | --atlas-hide hides a row class from the dump exactly as from the window, and hides only that class: sites go while stations and moons stay, the body list is untouched, and a body row keeps its true stations=/sites= counts. |
| `ui/1334-c-a-typo-in-atlas-hide-refuses-the-boot.txt` | harness | --atlas-hide refuses an unknown word (or an empty one) with a non-zero exit instead of silently hiding nothing, and refuses before the atlas prints anything. |
| `ui/1356-a-the-dossier-s-day-row-for-the-home-world-reads-the-civil-day.txt` | invariant | The System Atlas states the home world's day as one whole civil second-free day, so the authored solar lock and the duration formatter agree in the string a player reads rather than only in a float two layers under it. |
| `ui/1378-c-newgame-sheet-reaches-start-at-scaled-dpi.txt` | invariant | With ui_scale 1.4 from settings.json, the New Game sheet draws every row including Start, and clicking Start starts the game. |
| `ui/1394-a-no-drawn-row-overflows-its-window.txt` | invariant | In flight with Game Debug open, no registered row that still draws sticks out of its own window. |
| `ui/1395-a-f1-open-still-lets-the-title-menu-press.txt` | invariant | With Game Debug open, a Title Menu button still takes the click. |
| `ui/1434-a-f1-open-keeps-the-title-menu-clear.txt` | invariant | With Game Debug open at the title, its rows sit above the Title Menu's, and the menu's middle rows still take clicks. |
| `ui/1435-a-f1-panel-in-flight-clears-the-top-strip.txt` | invariant | With Game Debug open in flight, its rows start below the top strip instead of on it. |
| `ui/1435-b-f1-panel-opened-at-the-hub-re-slots-in-flight.txt` | invariant | Opening Game Debug at the hub and returning to flight moves its rows off the top strip. |
| `ui/1435-c-f1-panel-in-the-vab-clears-the-top-bar.txt` | invariant | With Game Debug open in the VAB, its rows start below the VAB top bar's rows. |
| `ui/1507-digits-free-by-default.txt` | invariant | Number keys 1-4 do not jump scenes out of the box. |
| `ui/1510-hub-surface-cam-steerable.txt` | invariant | The surface-mode hub accepts an RMB drag and keeps the dragged angle. |
| `ui/1554-a-engine-switch-in-the-part-window.txt` | invariant | Clicking Thrust in an engine's part window arms and disarms that engine: throttle on a switched-off engine drains nothing and pushes nothing, and clicking it again lights the burn. |
| `ui/1743-a-esc-cancels-a-rebind-capture.txt` | invariant | ESC during a rebind capture cancels it: the slot keeps its key and the next ESC still pops the scene. |

## render (138)

| case | kind | pins |
|---|---|---|
| `render/09-resolution.txt` | invariant | A resized window keeps the framebuffer and aspect correct. |
| `render/10-borderless.txt` | invariant | Borderless mode creates a fullscreen-desktop window. |
| `render/11-fullscreen.txt` | invariant | Fullscreen mode creates a fullscreen window. |
| `render/12-exclusive.txt` | invariant | Exclusive fullscreen is accepted or cleanly refused. |
| `render/13-frame-cap.txt` | invariant | The frame cap limits the frame rate to the requested value. |
| `render/14-postfx.txt` | invariant | The post-fx stack builds and applies without shader errors. |
| `render/15-postfx-alias.txt` | invariant | Sharpen aliasing stays within its configured bounds. |
| `render/21-display-mode-cycle.txt` | invariant | Cycling display modes round-trips and the window survives. |
| `render/23-surfmap.txt` | invariant | The Surface Map draws the body's shaded surface. |
| `render/24-surfmap-noshade.txt` | invariant | The Surface Map's no-shade mode draws without lighting. |
| `render/32-postfx-gamma-chain.txt` | invariant | A gamma chain applies each stage once. |
| `render/33-antialiasing.txt` | invariant | MSAA reaches the scene framebuffer, whose depth is float. |
| `render/34-postfx-color.txt` | invariant | Color post-fx applies the configured matrix. |
| `render/95-terrain-lod.txt` | invariant | Terrain LOD reaches the depth that carries collision under the camera. |
| `render/96-terrain-lod-farcam.txt` | invariant | A far camera still gets terrain collision under the ship. |
| `render/138-high-polar-equator.txt` | invariant | The high-polar bed is polar about the spin axis; inc is measured from the equator. |
| `render/139-plane-readout-tilted.txt` | invariant | Inc/LAN/LPe are measured in the map's default equatorial plane on a tilted body. |
| `render/140-plane-readout-untilted.txt` | invariant | On an untilted body the rail plane is the equator and LAN dashes for an in-plane orbit. |
| `render/141-plane-readout-ecliptic.txt` | invariant | The Ecliptic slot measures inc against the system plane. |
| `render/142-plane-readout-orbital.txt` | invariant | The Orbital slot measures against the ship's own plane and dashes LAN/LPe. |
| `render/143-map-plane-basis.txt` | invariant | Each map plane slot draws the basis it claims. |
| `render/144-spawn-equatorial-kerbin.txt` | invariant | The -eq beds spawn in the focus's equator on Kerbin. |
| `render/145-spawn-equatorial-uranus.txt` | invariant | The -eq beds behave on Uranus's 97.77-degree tilt. |
| `render/146-map-plane-basis-venus.txt` | invariant | A retrograde-spin body's map slots do not mirror each other. |
| `render/147-map-plane-basis-equatorial.txt` | invariant | The Orbital and Equatorial slots agree when they describe one plane. |
| `render/148-ocean-flat-earth.txt` | invariant | Earth's sea is painted flat instead of using the sphere shell. |
| `render/149-ocean-mesh-kerbin.txt` | invariant | Kerbin's sea uses the mesh sea with waves and glint. |
| `render/153-idle-occluded.txt` | invariant | An occluded window idles at the idle interval but the sim keeps ticking. |
| `render/154-idle-off.txt` | invariant | With idle off, a hidden window changes nothing and no counter appears. |
| `render/156-idle-rate-floor.txt` | invariant | The idle rate is clamped to physics_hz/8 and startup says so. |
| `render/157-view-live-unpainted.txt` | invariant | The Research Lab still advances the view snapshot without painting 3D. |
| `render/158-tracking-lod-live.txt` | invariant | The Tracking Station's terrain LOD keeps advancing behind the map. |
| `render/159-vab-view-live.txt` | invariant | The VAB's state pass takes a ship snapshot without terrain LOD. |
| `render/163-surfmap-launch-sites.txt` | golden | The Surface Map marks every launch pad on the mapped body. |
| `render/189-terrain-lod-drill.txt` | invariant | The terrain queue builds collision under the camera early. |
| `render/194-orbit-plane-overlay.txt` | invariant | The overlay draws the orbital and reference rings and their node ticks. |
| `render/195-orbit-plane-rot-frame.txt` | invariant | The overlay's reference normal is correct in the rotating frame. |
| `render/196-orbit-plane-coplanar.txt` | invariant | Coplanar planes produce one ring and no node tick. |
| `render/197-orbit-plane-no-orbit.txt` | invariant | A grounded ship gets no plane overlay. |
| `render/198-orbit-plane-target-slot.txt` | invariant | The Target orbit slot uses the target's conic about the focus. |
| `render/199-orbit-plane-target-none.txt` | invariant | With no target the Target orbit slot falls back to the ecliptic and says so. |
| `render/200-orbit-plane-target-ship.txt` | invariant | A vessel target's plane comes from its state through its frame. |
| `render/201-orbit-plane-target-grounded.txt` | invariant | A grounded target has no plane and falls back to the ecliptic. |
| `render/202-target-no-compute.txt` | invariant | Compute transfer off silences the solve but keeps the target's plane. |
| `render/203-map-node-markers.txt` | invariant | The map marks AN/DN per slot where the drawn orbit crosses the shown plane. |
| `render/204-markers-in-orbit-plane.txt` | invariant | Flight markers lie in the plane the overlay draws, including in the surface frame. |
| `render/205-plane-overlay-while-flying.txt` | invariant | A flying suborbital ship still gets the plane overlay. |
| `render/206-orbit-plane-keybind.txt` | invariant | F3 flips the same flag as the Settings checkbox. |
| `render/263-scene-target-msaa.txt` | invariant | MSAA is rebuilt live on the scene target, still over float depth. |
| `render/313-postfx-gamma.txt` | invariant | Gamma post-fx produces the expected output. |
| `render/350-map-fit-earth.txt` | invariant | The orbital map's initial zoom is the ship's apoapsis at 100 px. |
| `render/351-map-fit-small-body.txt` | invariant | The fit also zooms IN for a body far smaller than Kerbin. |
| `render/352-map-fit-follows-focus.txt` | invariant | A focus change refits the map to the new ship's orbit. |
| `render/353-map-fit-landed-body-floor.txt` | invariant | A landed ship opens framed on the body's disk. |
| `render/354-map-fit-open-conic.txt` | invariant | An escaping ship's map opens framed on its current radius. |
| `render/355-map-fit-switch-same-body.txt` | invariant | Switching ships around the same body refits the map to the new orbit. |
| `render/552-earth-air-levels.txt` | invariant | A body that authors a layer table reports that profile in its dossier instead of a temperature implied by a scale height. |
| `render/630-air-says-what-it-is-made-of.txt` | invariant | A body's dossier names the gases its air is made of, biggest first, and prints the share of that air a turbine can burn. |
| `render/676-perf-rows-add-up.txt` | invariant | --perf prints one [perf] row per window, each row's phases add up to the frame it measured, and it names WHICH draw. |
| `render/676-perf-rows-no-paint.txt` | invariant | A --no-paint run says so in its [perf] rows: the 3D pass reads 0 while the passes that still ran do not. |
| `render/717-dossier-says-the-air-moves.txt` | invariant | A body's dossier prints a row per authored wind level, with the altitude, the speed and the compass direction the air moves -- and the latitude band when its table has one -- while a body with no authored wind prints none. |
| `render/736-the-atlas-prices-the-sunshine.txt` | invariant | Every dossier in this file answers the sun -- the light at that body's orbit, the albedo the body authors, the temperature those two imply, the surface temperature the file authors, and the gap between them -- and the rows are ONE arithmetic rather than five independent printings: the black-body follows from the sunlight and albedo rows beside it, the gap follows from the black-body and the surface row, each body's sunlight follows from the star's own luminosity row and that body's semi-major axis, and a satellite whose page states the WRONG KIND of albedo says so beside the converted number. |
| `render/745-an-airless-world-still-paints-its-whole-range.txt` | invariant | A temperature map of a world with no air still paints its real span, and its log says so: no relief column, the ramp exactly the law's ends, and a picture that is not one flat colour. |
| `render/745-asked-for-a-temperature-a-world-without-one-says-why.txt` | invariant | Ask the Surface Map for a temperature this world cannot support and it dashes the temperature columns and names the reason -- a flat grey field and a sentence, not a colour nobody priced. |
| `render/745-the-surface-map-prices-every-pixel-it-draws.txt` | invariant | The Surface Map can be drawn as the ground's temperature instead of its albedo, and the picture stays honest about the numbers the model claims: its painted range lies inside a ramp whose cold end the ground's own height pulls down, and the area-weighted mean taken in T^4 comes back to the anchor once the height term is taken back off. |
| `render/745-the-surface-maps-chooser-actually-changes-the-picture.txt` | invariant | The Surface Map's Map combo switches what the sweep paints -- ground, ground+ocean, temperature -- each row says which picture it is, and switching re-bakes without a second keypress. |
| `render/746-the-surface-map-says-when-it-was-taken.txt` | invariant | The Surface Map prints the sim instant its pixels were baked at: the stamp is unchanged across 5 s of flying, matches a --surfmap-log t= value, and moves when Refresh re-takes the picture. |
| `render/760-perf-gpu-waits-for-the-gpu.txt` | invariant | --perf-gpu implies --perf, says what it is doing, and puts the GPU's wait inside the paint half. |
| `render/769-the-surface-map-draws-the-wind.txt` | invariant | --surfmap-map wind paints the air's speed and direction over the ground: Earth prints the speeds it actually drew between the ends its file states, the Moon refuses for want of air, Pluto refuses because its authored air has no wind rows, and the cursor reads the number under it. |
| `render/772-a-real-world-winds-its-bands.txt` | invariant | A shipped body whose wind table has many latitude bands draws one arrow row per band, one whose table has too few draws the uniform grid instead, and each prints which plan drew it and how many rows and cells that produced. |
| `render/786-the-shipped-corpus-flies-comets-and-calls-them-comets.txt` | invariant | The default corpus authors seven comets, the dossier calls each one a comet rather than an asteroid or a planet, each is named by its MPC designation, and the designation rule is what keeps 252P/LINEAR from being a second body called LINEAR. |
| `render/794-a-lagged-world-with-mountains-prices-the-ends-it-can-reach.txt` | invariant | On a body that authors BOTH a phase lag and a height term, the palette is measured from the field the sweep actually paints: it reaches its own cold end and its own hot end exactly, it sits below the law's night end where the mountains are and inside the law's day end where the lag is, and the pairing the sweep refused to use -- coldest light standing on tallest ground -- would have promised colours no pixel ever wears. |
| `render/794-b-shipped-world-lags-its-star-and-says-so.txt` | invariant | A world the shipped catalogue now gives a phase lag paints its hottest ground a fifth of a day after noon, its picture stops reaching the hot end of its own law, and the sphere still radiates exactly what the star delivers. |
| `render/794-c-a-shipped-world-the-pass-left-unlagged-peaks-at-noon.txt` | invariant | The same instrument on a shipped world the thermal-parameter pass left WITHOUT a phase lag answers this instant's light: its hottest ground sits under the star, its picture reaches both of its law's ends, and the sweep says there is no knob by printing a dash rather than a 0.0 someone typed. |
| `render/794-the-ground-lags-its-star-and-the-map-says-so.txt` | invariant | A body that authors surface.lag_tau paints its hottest ground AFTERNOON rather than under the star, its palette moves inside the law's own ends so the picture still reaches both of them, and the anchor the swing is anchored to does not move at all -- and the hot spot rides with the sun as the sim runs, rather than being pasted to a longitude. |
| `render/794-the-worlds-nobody-gave-a-lag-still-peak-at-noon.txt` | invariant | A body whose file states no lag is untouched by the lag machinery: the log DASHES its knob rather than printing a zero, its palette is exactly the law's two ends, its hottest pixel is under the star to within half a pixel column, and the picture reaches that day end -- while the sun itself walks across the grid between bakes, so the noon hot spot is proved to follow the star rather than to sit at a fixed longitude. |
| `render/810-map-fit-tracking-switch.txt` | invariant | The Tracking Station map fits the newly selected hull's body and orbit. |
| `render/831-a-surfmap-asked-wider-than-it-can-resolve-says-so.txt` | invariant | --surfmap-n past the ceiling is refused at parse time with the cost that ceiling stands for, and nothing is baked -- rather than booting a run whose bake reads as a hang. |
| `render/831-b-surfmap-asked-smaller-than-its-grid-says-so.txt` | invariant | --surfmap-n under the map's own 16-column floor is refused at parse rather than quietly baking at 16 and reporting a picture the player did not ask for. |
| `render/839-a-second-bake-of-a-hill-reuses-its-heights.txt` | invariant | Baking the same world at the same size twice samples the ground's height ONCE: the second picture reports the same floor, ceiling and lapse cost as the first, paints a field that still moves with the season, and costs a small fraction of the first bake's sweep_ms. |
| `render/841-a-second-ground-picture-reuses-the-hill-the-first-one-measured.txt` | invariant | The ground picture samples the ground's height ONCE per pixel and keeps the grid it sampled: a re-bake of the same world at the same size says elev_cache=hit, prints the same base-colour means digit-for-digit, and costs a small fraction of the first bake's sweep_ms. |
| `render/870-parked-on-a-world-that-does-not-turn.txt` | invariant | A hull with no prograde to report dashes prg/rtg instead of printing a bearing made of solver residue. |
| `render/870-prg-dash-on-a-polar-pad.txt` | invariant | A hull parked where the ground does not move dashes prg/rtg rather than pointing at solver residue. |
| `render/872-b-air-platform-mark-has-no-conic.txt` | invariant | The map marks a wind-riding platform as a point: marker, name, no orbit line. |
| `render/872-c-tracking-map-marks-stations-too.txt` | invariant | The Tracking Station's map marks each orbital station around its focus body, conic included. |
| `render/872-d-map-marks-stay-marked-under-warp.txt` | invariant | At high time-accel the map dump still reports the marks a window drew this frame. |
| `render/872-orbital-station-on-the-map.txt` | invariant | The orbital/Tracking maps mark each orbital station around the focused body, conic included. |
| `render/873-b-relative-velocity-markers-follow-a-station.txt` | invariant | The HUD's target relative-velocity markers are placed for an orbital station, from the velocity its pose law drives. |
| `render/892-radial-pair-in-a-tipping-bubble.txt` | invariant | Inside a building bubble whose deck tips, the radial in/out pair tracks the planet instead of the station. |
| `render/1133-b-surfmap-marks-the-polar-pad.txt` | golden | The Surface Map marks all eleven of Kerbin's ground sites. |
| `render/1145-b-no-selected-target-no-mark.txt` | invariant | With no transfer target selected the HUD places no target mark. |
| `render/1145-c-body-target-mark-sits-on-the-authored-mun-distance.txt` | invariant | A body target gets the mark at its centre, at the Kerbin-Mun distance its authored orbital rate implies. |
| `render/1145-target-mark-is-placed-at-the-selected-station.txt` | invariant | The HUD marks a selected transfer target at the target's own point: station kind, at its authored orbit radius, with the marker handed the eye-to-target direction. |
| `render/1146-a-approach-ladder-points-out-of-the-targeted-port.txt` | invariant | A targeted docking port shows a ladder of 2 m squares normal out of the face it presents to the armed hull, sized and spaced by one set of constants, and it stops when the dock consumes the intent. |
| `render/1146-b-approach-ladder-counts-rungs-up-to-its-reach-and-then-says-nothing.txt` | invariant | Out along the bore the ladder highlights the rung at the port's own face gap and, past its 20 m of rungs, stops claiming a rung at all rather than sticking at the last one. |
| `render/1146-c-approach-ladder-stays-dark-while-the-gate-refuses-the-pair.txt` | invariant | Warp puts the targeted station on the rails, the capture gate refuses the pair for that named reason, and the ladder draws nothing rather than holding up a 20 m guide for a mate that cannot happen. |
| `render/1283-a-the-map-arrow-points-along-the-ground-track.txt` | invariant | The Surface Map arrow's east/north/hs/hdg are the hull's GROUND track: the clamp law sets its length, and the vector minus the body's wind is the air the aero law bills, pointed at the nose -- while the track itself runs 13 deg off that nose. |
| `render/1283-b-a-parked-hull-gets-no-arrow-not-a-jitter-stub.txt` | invariant | A landed hull's Surface Map rows report a ground speed under the deadband, an arrow length of zero, and a dashed bearing -- while the window is demonstrably open and marking its sites. |
| `render/1284-a-surfmap-marks-a-strip-differently-from-a-pad.txt` | golden | Every Surface Map mark says which kind of ground it is: six runways, five pads. |
| `render/1301-a-title-backdrop-stands-over-the-equator.txt` | golden | A title backdrop must frame the body pole-up and let the surface creep past. |
| `render/1301-b-a-backdrop-drag-stays-in-the-equatorial-band.txt` | golden | A drag on the backdrop tilts about 20 deg either way and never to the poles. |
| `render/1301-c-space-center-re-parks-the-backdrop.txt` | invariant | Entering the space center re-parks the backdrop instead of keeping the title's angle. |
| `render/1319-a-the-crowded-surfmap-places-names-not-paints-them-together.txt` | invariant | Every Kerbin site keeps its mark, the northern pair keeps BOTH names because one moves to its glyph's other side, and a name that cannot be placed anywhere says so instead of vanishing. |
| `render/1319-b-unchecking-site-labels-says-off-not-hidden.txt` | invariant | Ticking Site labels off switches every Kerbin row's label column to "off" -- a different spelling from "hidden" -- and the eleven marks keep drawing. |
| `render/1319-c-three-airfields-in-one-glyph-count-all-three.txt` | invariant | The hover line counts every site standing in one glyph and names the nearest of them, and a mark pinned against the map's edge says which face its name really landed on. |
| `render/1321-a-parked-hull-shows-its-nose-on-the-surface-map.txt` | invariant | A hull standing still on the surface gets a heading tick on the Surface Map, and the figure behind it is the same heading the pilot reads rather than a bearing off ground speed. |
| `render/1324-a-seam-site-answers-the-cursor-on-both-copies.txt` | invariant | A site whose glyph straddles the Surface Map's seam is a mark on both copies: hovering the far-edge sliver of Heathrow reports Heathrow, and the frame carries exactly one twin row per straddling site. |
| `render/1345-c-a-parked-skiff-lays-no-gates-for-either-strip.txt` | invariant | A skiff parked on the KSC runway lays no gate squares whichever ground row the TARGET window picks: with nothing picked the row dashes the distance and says none for the funnel, pointed at its own runway it says authored but the ruler has run out of span, and pointed at the launch pad a real distance away it has a real reading and still no gates, because a pad authors no funnel. |
| `render/1479-a-pad-lit-verdict-follows-the-star-through-a-dusk.txt` | golden | --pad-shadow-log's lit= tracks the star through a dusk and turns off while the star is still above the geometric horizon. |
| `render/1479-b-a-parked-pad-reuses-its-shadow-verdict.txt` | golden | --pad-shadow-log's march= shows a parked pad reusing its verdict, and a reused verdict agreeing with the march it replaced. |
| `render/1481-a-the-sky-dims-toward-its-dim-not-into-a-stray-number.txt` | invariant | A sun inside the view cone dims the sky by a ramping, bounded number that survives a quickload. |
| `render/1506-a-dusk-ground-holds-a-level-under-a-lit-dome.txt` | golden | --look-hist's row bands put the ground off #000000 at a dusk pose, at a level within an order of magnitude of the day frame. |
| `render/1506-b-daylight-ratio-holds-while-the-dusk-fill-is-shut.txt` | golden | At a high star the same witness lands on the daylight law, so the dusk fill cannot be lifting the day frame. |
| `render/1523-a-a-load-starts-the-camera-shake-from-zero.txt` | invariant | A load zeroes the camera shake rather than inheriting the offset a mid-burn world left behind. |
| `render/1569-a-the-live-patch-widths-sit-inside-the-cell-law-s-bracket.txt` | invariant | The patch widths the live tree builds sit inside the bracket the depth law enumerates. |
| `render/1570-a-ground-under-a-hull-does-not-wait-for-the-worker.txt` | invariant | Under a fast-forwarded start, the tree reports a collision mesh under a pad-spawned hull within the first sampled half second of sim rather than after five. |
| `render/1570-b-a-hull-arriving-mid-run-gets-ground-too.txt` | invariant | A hull that reaches the surface mid-run has collision meshes under it at the next sampled second rather than a minute later, and the missing-ground tripwire stays quiet. |
| `render/1571-a-the-biome-picture-counts-the-area-it-paints.txt` | invariant | A biome bake colours every pixel by the body's region law, logs each region's share of the area, and reads the cursor's word from that same law. |
| `render/1571-b-a-banded-world-refuses-the-biome-picture.txt` | invariant | A banded world's biome bake dashes its census, names why in the log, and says the same reason in one word under the cursor. |
| `render/1572-a-the-free-camera-takes-a-place-not-a-world-coordinate.txt` | invariant | --free-cam-llh puts the free camera over a map point and --free-cam-look points it by compass, so a pose is a place rather than a world coordinate. |
| `render/1572-b-a-compass-heading-without-a-place-refuses-the-boot.txt` | harness | A compass heading without the point it is a heading FROM refuses the boot. |
| `render/1573-a-a-small-window-still-gets-ground-under-the-ship.txt` | invariant | A small window still gets ground at the leaf cap under the ship, not a 6-patch planet. |
| `render/1576-b-ground-is-built-where-the-camera-reaches.txt` | invariant | Pinning the collision level below the visual cap gives a far camera collision meshes under the ground it draws. |
| `render/1583-a-the-sun-row-says-whether-a-place-is-lit.txt` | harness | --sun-place prints the star's elevation over the place a shot is taken at, so a terrain pose can be marked night instead of guessed from pixel luma. |
| `render/1583-b-half-a-place-refuses-the-boot.txt` | harness | --sun-place wants both numbers of a place; a bare longitude is refused at the door rather than half-answer |
| `render/1607-a-the-region-name-follows-the-latitude-the-ground-colour-paints.txt` | invariant | A body that authors a latitude colour ramp names its dry and polar belts in the census and under the cursor, not only its height buckets. |
| `render/1611-a-boot-never-asks-for-a-uniform-no-stage-names.txt` | invariant | A default boot prints no loader-audit line: no "which no stage names" uniform typo and no "bound attrib" unlink ERROR. |
| `render/1615-a-no-draw-site-asks-for-a-name-that-was-never-registered.txt` | invariant | Every uniform a draw site asks for by name is registered on the program it binds, so no draw silently skips setting one. |
| `render/1633-a-the-ice-sheet-keeps-its-colour-above-the-fade-line.txt` | invariant | the latitude colour reaches a 2 km polar upland and leaves a 3.4 km slope alone |
| `render/1634-a-the-biome-word-and-the-ground-colour-agree-below-the-cut.txt` | invariant | the ground under a biome word takes that word's colour, to the height where mountains start |
| `render/1634-b-an-ice-word-holds-above-the-mountain-cut.txt` | invariant | ice is the climate at any height, so the latitude colour keeps painting it there |
| `render/1637-a-a-colour-picture-redraws-once-its-terrain-is-measured.txt` | invariant | the Surface Map repaints a deferred body after its terrain is measured |
| `render/1638-a-what-a-patch-painted-agrees-with-the-params-the-body-publishes.txt` | invariant | the mesh under one point was painted from the params the body publishes today |
| `render/1639-b-an-audit-count-names-what-it-wanted.txt` | invariant | A malformed --terrain-transect count refuses by name, and a huge one cannot out-run --timeout. |
| `render/1641-a-the-colour-sheet-says-it-predates-the-terrain-measurements.txt` | invariant | A colour sheet baked before a world is measured labels itself, and the label clears when the measurements land. |
| `render/1641-b-a-ramp-field-sheet-does-not-re-take-when-the-terrain-lands.txt` | invariant | A temperature sheet is baked once and left alone, even when that world's terrain lands later. |
| `render/1641-c-a-banded-world-s-sheet-does-not-wait-for-its-terrain.txt` | invariant | A gas giant's colour sheet is not re-taken when its terrain lands, and is never called a guess. |
| `render/1687-a-the-cull-sphere-only-hides-ground-that-barely-moves.txt` | invariant | No live patch spans enough of its own width to make the cull sphere's drop unprovable. |

## harness (24)

| case | kind | pins |
|---|---|---|
| `harness/01-smoke.txt` | canary | The binary boots, opens a window and exits on --timeout with no GL or crash line. |
| `harness/35-compound-check.txt` | harness | The compound-check self-test reproduces the staged compound. |
| `harness/136-ui-list-title.txt` | harness | The live imgui registry reports the title menu's labels. |
| `harness/137-ui-click-failures.txt` | harness | A bad --ui-click path fails loudly as not-found, never as a stray click. |
| `harness/155-idle-headless-never.txt` | harness | The offscreen driver never reports the window occluded. |
| `harness/169-a-covered-click-fails-loudly.txt` | harness | A --ui-click whose point imgui resolves to a different window refuses with MISMATCH instead of passing as the aimed widget. |
| `harness/169-b-scrolled-out-row-reports-not-found.txt` | harness | A palette row scrolled out of view reports not found rather than clicking a stranger, and --ui-scroll makes it clickable. |
| `harness/175-sim-press-digit-keys.txt` | harness | Digit keys sent by --sim-press parse as digits, not raw SDL keycodes. |
| `harness/272-ui-click-disabled-widget.txt` | harness | A click on a disabled widget lands but activates nothing. |
| `harness/274-ui-combo-map-plane.txt` | harness | A Combo is addressable by its label and its popup by nesting depth. |
| `harness/280-ui-focus-refuses-window-covered-part.txt` | harness | --ui-focus refuses a part whose every picking pixel stands under a window, naming that window, instead of clicking a neighbour, and refuses a part the zoomed camera no longer shows at all with its own message. |
| `harness/281-ui-focus-after-orbit.txt` | harness | --ui-focus lands after the camera is orbited. |
| `harness/282-ui-focus-unknown-part.txt` | harness | --ui-focus says an unknown part is unknown rather than clicking empty space. |
| `harness/343-screenshot.txt` | harness | F12 writes a PNG under the data dir's screenshots/ and toasts the outcome. |
| `harness/379-periodic-log-warp-rate.txt` | harness | A periodic log samples at a wall-clock rate whatever the warp. |
| `harness/402-timeout-run-says-what-it-simulated.txt` | invariant | A wall-clock run prints how much sim time it simulated, and that figure agrees with the sim clock its own log rows sampled. |
| `harness/447-log-rows-name-their-ship.txt` | harness | Every log row says which vessel was active when it printed, so a CHECK can weigh one ship's rows instead of a list that changes vessel mid-run. |
| `harness/662-record-trace-agrees-with-the-log.txt` | invariant | --record writes a trace whose rows are the readings --drag-log printed at the same ticks plus the numbers the SURFACE and ORBITAL windows show, and four of them land per log row. |
| `harness/666-no-paint-costs-pixels-only.txt` | harness | --no-paint flies the same cruise, keeps the HUD readouts live and still paints a frame F12 asks for. |
| `harness/1406-a-key-map-from-a-newer-build-says-so.txt` | invariant | settings.json with a keybinds_version above the current one prints that this build does not know it. |
| `harness/1422-a-ui-scroll-window-name-vs-row-name.txt` | harness | A slash-free --ui-scroll target takes the window only if it can scroll; "Name/" takes the window reading and refuses rather than scrolling a same-named row. |
| `harness/1431-a-missed-path-names-its-neighbours.txt` | harness | A --ui-click that finds nothing names the closest live rows, and stays quiet when nothing is close. |
| `harness/1442-a-ui-scroll-refuses-a-name-that-is-both-window-and-row.txt` | harness | --ui-scroll "Settings" refuses as ambiguous when a scrollable Settings window and a same-named row are both up, and "Settings/" aims the window. |
| `harness/1586-a-green-boot-says-none-of-the-alarm-words.txt` | harness | A healthy boot prints none of the alarm words, so grepping a clean run's output for them finds only real red. |

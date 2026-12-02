# Finding 02 - the aerodynamics issue backlog, inventoried

Read-only pass over the tracker. Snapshot date 2026-12-02. Sibling: `01-force-pipeline.md` (the same laws as code). This file is about what is *ticketed*, what that implies is already done, and what nobody has written down yet.

## 1. How this was gathered, and the totals

`python3 utils/tea.py ls --state all --all --keyword <str>` was run over 30 named keywords (aero, lift, drag, mach, supersonic, wave, stall, reentry, chute, air, wind, atmosphere, stability, trim, fin, wing, rotor, prop, hover, descent, glide, `angle of attack`, shock, heat, fairing, paraglider, knock, occlu, crosswind, landing and a few ad-hoc ones) and the results deduped by `index`: 725 distinct issues answered at least one keyword. There is no `--label` flag, so the label filter was applied to the returned JSON by hand - `python3 utils/tea.py ls --state all --all` with no keyword answers the whole tracker (1341 issues), and the `labels` arrays were counted directly. Bodies and comments were then read with `python3 utils/tea.py show <idx> --comments` for **174 issues**: every open issue whose subject is aerodynamics or flight-model behaviour (92) plus every closed issue that names a law, a measurement or a pinned number (82). Very long bodies were clipped at 1300-2200 characters, so a handful of the longest argument threads were read as far as their numbers rather than to their ends. Nothing was created, edited, commented on or closed; no source file was touched.

| measure | value |
|---|---|
| issues in the tracker | 1341 (as of 2026-12-02 10:00Z; #1353 was filed mid-pass) |
| carrying `Topic/Aero` | **108** (63 open, 45 closed) |
| open `Topic/Aero` by priority | 12 High, 34 Medium, 17 Low |
| open `Topic/Aero` by kind | 33 Bug, 27 Enhancement, 1 Testing, 1 Feature, 1 Documentation |
| carrying `Topic/Atmosphere` | 66 (22 open, 44 closed); `Topic/Flight` adds nothing beyond `Topic/Aero` |
| rows in the table below | 199 (all 108 `Topic/Aero` + 91 un-labelled flight-model/atmosphere/tooling issues) |

Rows marked **†** carry no `Topic/Aero` label but are aero or flight-model subjects (jets, gear and runway behaviour, spawn beds, wind readouts, the ascent schedule). Two families are deliberately *not* tabled, to keep this readable: the air-catalogue authoring/data-provenance tickets (#684, #685, #689-#692, #696, #703, #707-#710, #713, #738, #742-#745, #758, #762-#767, #772, #776-#779, #788-#794, #824-#828, #854) and the HUD approach/HSI tickets (#1341-#1352), which are navigation geometry rather than aero laws.

## 2. The themed table

Themes are physical, not ticket order. A ticket appears once, under its dominant theme; the cross-references that matter are in sections 4 and 5. Titles are verbatim from the tracker; the last column is what the body actually says, compressed.

### Lift coverage: which parts produce lift

The live question is not whether the law can lift a hull - #1097 landed `body_lift` - but which catalogue part opts in, where that lift acts, and what it is fitted against.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #1336** † | open | Medium | M | Add body lift to parts | one line: `body_lift` is implemented but no shipped part carries it |
| ** #1097** | closed | Low | L | The hull makes no lift at all, so shuttle- and lifting-body-style craft can't glide like the real thing | the law that gave the hull its own normal force, `q x cl x visible x sin a x cos a`; landed with a refusal pinned in test_aerosweep |
| ** #1106** | closed | Medium | - | Body lift acts at the bolt and never shows in CLa/SM: lifting hulls have no center of pressure | body lift lands on the part's BOLT and showed in no CLa/SM; the projected-centroid arm and the fold are the fix |
| ** #1107** | closed | Low | - | The lifting-body family's drag and lift anchors were never fitted against each other | `liftbody_4m`'s lift and drag anchors were never fitted as a PAIR; best-glide closed form 1.03, measured peak 1.0274 |
| ** #1140** | open | Low | M | Nothing checks a hull part's lift/drag pair at load: a mod's part can glide 4.7:1 with no wing | no load-time check on that pair for mods: `body_lift 3.0` glides 4.74:1 with no wing aboard and `make test` stays green |
| ** #1141** | open | Low | M | A thick hull part bills body lift on the silhouette it shows now, so it beats a Newtonian plate below ~25 deg | body lift rides the LIVE silhouette, so a thick part beats a Newtonian plate below ~25 deg and reads 40% under at 45 |
| ** #1109** | open | Low | M | The hull slope fold freezes shadow AND centroid: it is the slope of frozen geometry, not of the law | the shipped CLa/SM fold freezes `visible` and `cp` while tilting only the flow - the slope of frozen geometry, not of the law |
| ** #1110** | open | Low | S | Hulls with no body_lift part still pay 3 of the 6 per-part silhouette columns nobody reads | hulls with no `body_lift` part still pay the three cp columns: ~4.6 MB and ~2.9k allocations at 200 parts |
| ** #1111** | open | Low | S | The body-lift arm on a chart HIT is untested in the vehicle (only in test_drag's memo) | the body-lift arm is only ever exercised on a chart MISS in the vehicle; the blended HIT route has no end-to-end pin |
| ** #1108** | open | Low | M | VAB Aero row cannot price hull lift: buildStability walks defs, not silhouettes | the VAB Aero row still prices only wings - `buildStability` walks defs and has no silhouette to take a slope from |
| ** #478** | open | Medium | S | a wing's lift area is its whole planform; a fin's is half its own | two area conventions in one catalogue: wing `lift_area` = whole planform, fins = half their plate; a test now pins both exactly |
| ** #555** | open | Medium | S | A wing's lift slope ignores its aspect ratio | every lifting part authors `cl 6.0` (an infinite wing); the span for the finite-wing correction is already one call away |
| ** #556** | closed | - | M | A wing split into two panels pays twice the induced drag of the same wing in one piece | a two-panel wing pays TWICE the induced drag of the same wing in one piece - the overcharge is exactly the panel count |
| ** #565** † | open | Medium | M | A wing should be one wing because it is connected, not because it is close | panels should be one wing because they are CONNECTED (root/tip nodes), not because a 20 deg tolerance happened to pass |
| ** #562** | open | High | M | A lifting system adds up how hard its surfaces push, not which way | `aeroSysLiftOverQ` sums \|lift\|, so a trimmed tailplane's up-load and its tabs' download ADD instead of cancelling |
| ** #455** † | closed | High | - | A wing pays ~8 m2 of drag for the 2 m2 of lift it declares | the drag rewrite's origin: a wing lifted as 2 m2 and was billed ~8 m2 of flat plate, L/Dmax 0.56 |
| ** #462** † | closed | High | - | Wings should drag as wings, not as the box drawn around them | wings were charged the convex hull drawn around them and earned ZERO drag for their lift - the induced law's origin |
| ** #559** | closed | - | S | A wing sideways to the wind is charged its whole planform, not its 0.1 m of thickness | flow along the span charged the whole planform: a wing in sideslip paid 8 m2 for 0.1 m of aluminium |
| ** #570** | closed | - | M | The skiff is moulded inside itself: the tail sits in the wing, the rudder in the fin | the shipped skiff's tabs sat INSIDE the surfaces they hinge to (0.50 m of a 0.70 m chord) and merged the tail into the wing |
| ** #567** | closed | - | M | The skiff's body is too short for its wing chord, and lengthening it costs lift | body too short for its chord; span 14 x chord 1.2 chosen (AR 11.7) and the design point in res/ships/README.md moved |
| ** #568** | closed | - | M | The sample plane should be a pod on a fuel tank, not one moulded fuselage | the template airframe went from one moulded spindle back to pod + tank, which re-exposed the blunt-body bill |
| ** #490** † | closed | Low | - | The shipped planes are bricks: 1.2:1 glide, no fixed tail, glider has no elevator | both shipped planes were bricks - 1.2:1 glide, no fixed tail, glider had no elevator; the per-part audit starts here |
| ** #557** | closed | - | S | The shipped skiff can no longer hold 7000 m: the airframe budget, not the law, is the limiter | the skiff stopped holding 7000 m: the itemised bill (form CdA 1.63 m2, L/D 2.8), not the law, is the limiter |
| ** #1203** † | open | Medium | M | The sample glider's hull drag now pulls in front of its own balance point | a part re-weigh (#1171) put the glider's hull drag AHEAD of its balance point: FormCp -0.06 -> +0.17, SM +0.55 -> +0.31 |
| ** #1178** † | closed | - | - | Wings and fins are shaded like soft pillows, not boxes | cosmetic but the same geometry: wings and fins shaded like soft pillows, not like the boxes the law bills |

### Drag, silhouette and occlusion

One union silhouette, one area-weighted mean cd, one credit per strip. Almost every ticket here asks who pays for which strip, and whether that matches the shape on screen.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #945** | closed | Medium | M | Parts hidden inside the ship's silhouette still argue their cd in the hull mean | the mean cd carried weights for parts the union had already hidden (SUM projA 267.65 against unionA 170.17) |
| ** #947** | closed | Medium | M | the hull never pays for the SIDE of a body, so its push sits wherever the frontal discs are | the hull never paid for the SIDE of a body; landed the crossflow normal force `SideCdA` and its lever `SideCp` |
| ** #1238** | open | Medium | M | The hull's sideways air push is billed only on parts hidden behind other parts | that side force is billed almost entirely on parts the air CANNOT see: the nose cone owns 3.11 of 4.90 m2 and bills 0.00 |
| ** #1237** | open | High | M | A plane's drag jumps 54% between level flight and 3 degrees because its side is priced like its front | the frontal bill grows linearly with AoA (`unionA = A_front + 14.2 m2 x sin(AoA)`): +54% from level to trim angle |
| ** #1101** | open | Low | M | Crossflow strip ignores SIDEWAYS cover: a flank buried in another body still bills full | the strip asks who hides me ALONG the flow, never who hides my FLANK - a body buried laterally still bills full |
| ** #1103** | open | Low | S | The crossflow side strip charges a round part's bounding SQUARE: up to 41% over at diagonal flow | the strip is a bounding box, so a round part at diagonal flow pays the SQUARE: up to sqrt(2), ~41% over |
| ** #1104** | open | Low | M | The #947 side force's watts are booked nowhere the heating hooks read | the crossflow force's watts are booked in no per-part column, so a heating law reading them under-counts ~3x |
| ** #936** | open | Medium | S | a nose-first rocket pays a blunt disk: tank forward cd 1.0 vs fuselage 0.1 | `jet_tank_*` authors cd_forward 1.0 while the geometrically identical `fuselage_*` authors 0.1 - and every rocket is tanks |
| ** #558** | open | Medium | S | A long thin tank is charged the drag of a flat plate | a slender 0.4 x 2 m tank is charged flat-plate drag; the honest slender-body figure is ~5-10x smaller |
| ** #1211** | open | Medium | M | A fast hull is priced by whatever sits at the front, and our nose caps are discs | `silhouetteBill` credits every strip to the upwind-most part, so a fat nose cap prices the whole ship (cd 1.125 either way) |
| ** #1212** | open | Medium | S | We say a flat end is worth at most 1.35 cd, and bill a capsule's base at 1.56 | the generator caps a flat end at 1.35 physical cd, then bills capsule and nose_cap bases at 1.3 x 1.2 = 1.56 |
| ** #463** † | closed | Medium | - | Cache the real silhouette of a ship instead of the box around it | landed: the real union silhouette replaced the box around it, and the union needs ONE shared projection plane |
| ** #473** | open | Medium | M | silhouette cache: the blend misses ~8% where the union jumps (and the tangent grid blows up at the rim) | the 31x31 chart blends up to 8.3% wrong exactly where the union KINKS as a part slides in or out of another's shadow |
| ** #474** | open | Medium | M | the silhouette union is quadratic in part count: a big station pays ~0.6 ms per aero substep | project-and-union is pair-wise quadratic: 0.582 ms/pass at 200 parts, and every cache node fill pays it again |
| ** #949** | closed | Low | M | Crediting silhouette strips is quadratic in how many parts overlap at one station | crediting the strips is quadratic in how many parts overlap at one station - 2.87x the merge at 200 parts |
| ** #958** | open | Low | M | A tumbling ship never warms the silhouette memo, so it pays an exact air pass every substep | a tumbling ship never warms the chart, so it pays an exact pass EVERY substep: 17.1 ms/pass for a dense 400-part stack |
| ** #1139** | open | Low | S | The aero silhouette chart mallocs six buffers every time it fills a node | filling one chart node costs six mallocs; ~1,300 fills across 400 s of autopilot ascent |
| ** #796** | open | Low | S | The air under a hull is looked up several times per tick at the same place | `airRelativeVel` re-runs the wind lookup six-plus times per hull per tick at one unchanged position |
| ** #512** | closed | - | M | The centre of pressure is the mean of part MOUNTS, not of the silhouettes the drag is charged on | landed: the cp moved from the mean of part MOUNTS to each part's own projected-silhouette centroid |
| ** #514** | closed | Medium | S | cp is weighted by the parts' summed areas, not by the union the force is charged on | still open: cp is weighted by the SUM of part areas while the force is charged on the UNION, so overlaps are counted twice |
| ** #491** | open | Medium | M | hull drag hangs off one point: a long spinning ship can read 0 N or get pushed forward | the whole hull bill hangs off ONE point, so a long slow tumble can read 0 N or be pushed FORWARD past \|w\| = v/L |
| ** #502** † | closed | Medium | - | --drag-cd scales the drag bill but not the lift that earns it | `--drag-cd` scaled the drag bill but not the lift that earns it, so the knob manufactured fictional L/D |

### Transonic, supersonic, hypersonic

Mach arrived (#543) as a lift-slope correction plus Ackeret wave drag on SURFACES only. Bodies, the shape of the band, and the hypersonic regime are the open edge.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #543** † | closed | High | - | rockets fly past Mach 1 and the air law never notices | landed: no law knew Mach at all - A5 gave `liftSlopeMach`, A5b gave `waveCd`, both surfaces only |
| ** #552** † | closed | High | - | The air is one exponential: no temperature, no pressure, no speed of sound | landed prerequisite: density was the air's only physical quantity, so no temperature, pressure or speed of sound |
| ** #634** | closed | - | S | a wing's peak lift should DROP approaching Mach 1, not rise with the slope | closed as the diagnosis of what the slope correction did wrong: CL_max rides the slope up instead of collapsing |
| ** #633** | open | Medium | M | A wing's peak lift grows with Mach and its stall angle never moves | CL_max 2.10 at M0 to 3.17 at M0.75, while the stall angle stays one authored number at every Mach |
| ** #635** | open | Medium | S | A wing pays more drag near Mach 1; a capsule pays exactly the same | surfaces pay wave drag, bodies pay none: a capsule at Mach 4.43 bills the cd it would bill taxiing a runway |
| ** #1210** | open | Medium | M | A body's cd steps at Mach 1; our join ramps, and the lifting body's lift has no band | the supersonic join is a straight line where a blunt body STEPS, and `body_lift` has no Mach rule at all |
| ** #1099** | open | Low | L | Hypersonic flow should push on each hull face directly - groundwork for reentry heating and stress | Newtonian per-face pressure (`Cp = 2(v.n)^2`) as the substrate for reentry heat and stress; probe integrated over the real hulls |
| ** #631** | closed | - | S | Nothing flies through the layered air yet | landed: Earth's layered profile had unit tests and a dossier pin but no case ever put a hull inside it |
| ** #929** † | open | Low | S | A ~1 km taper under the air shell would remove the drag step - parked as a fudge | parked deliberately: a ~1 km taper under the air shell would smooth the drag cliff, but it is a made-up gradient |
| ** #816** † | open | Medium | S | Kerbin's air stops dead at 85 km: 300 N of push at 84 km, nothing at 86 km | Kerbin's air stops dead at 85 km: 300 N of push at 84 km and nothing at 86 km |

### Stall and post-stall

The soft cosine droop is the whole post-stall story. Its emergent damping is right in places and runs the airframe in others.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #503** | closed | - | S | A rudder's pull never stalls: 20 deg of travel buys the same force per degree as 1 deg | landed: a deflected surface never stalled - cl_control 6.0 all the way to the 20 deg stop, CL 2.1 from a 0.6 m2 fin |
| ** #487** | open | High | M | Past the stall angle a spinning wing feeds its own tumble instead of damping it | inside the droop the sweep's added moment lines UP with the rate, so a spinning wing pumps its own tumble |
| ** #508** | open | Medium | S | A steering surface the flow has gone past still pushes at full strength | `controlForce` answers deflection only: a fin the flow has gone over keeps full side force and kicks at broadside |
| ** #561** | open | High | S | A control surface held into the wind pays shape drag for the angle it is NOT at | a held surface pays shape drag for the angle it is NOT at (sin^2 22.8 read where the tab actually sits, nearer 43 deg) |
| ** #506** | open | Medium | M | A surface deflected 20 deg into the flow adds no shape: the hull union and partCd never see the hinge | a plate hinged 20 deg into the flow adds no area to the union and no cd to partCd - only the induced bill |

### Stability, trim and handling qualities

The static margin exists. The yaw margin, the arms it is measured on, the induced terms it ignores, and the trim that consumes its travel are all still open.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #483** | closed | - | M | Every surface feels the ship's velocity at its COM, never its own | landed: every surface felt the COM's velocity, so a rotating airframe got no damping from the rotation itself |
| ** #486** | closed | - | M | The hull's form drag still uses the COM's flow, so a rotating hull gets no damping from it | landed: the HULL's form drag still used the COM flow, so the biggest area on most ships could not damp a rotation |
| ** #494** | closed | - | M | A trimmed surface costs nothing: control force has no induced drag | landed: a surface held at 12 deg forever made download with no induced-drag bill for it, which made trim too strong a lever |
| ** #448** | closed | - | M | Wings push down when you raise the nose (AoA sign is inverted) | landed: the AoA sign was inverted against every other flight game, so wings pulled the ship DOWN |
| ** #454** † | closed | High | - | A lifted airframe has no pitch stability: AoA runs away to the stall band | landed as a diagnosis: no restoring moment and no pitch-rate damping, and the lifting parts sat at the COM so their moment was ~0 |
| ** #450** † | closed | Medium | - | Sideslip is computed every substep and thrown away | landed: Beta was computed every substep and thrown away - no readout and no beta-dependent law |
| ** #507** | open | High | M | The static margin the log prints ignores both induced-drag terms, and a canard's trim would push it the wrong way | the printed SM ignores BOTH induced bills, so a canard-trimmed airframe gets a margin contribution of the wrong sign |
| ** #500** | open | Medium | S | A static margin in metres cannot be compared between airframes | SM +0.60 / +0.55 / +0.64 m are three different amounts of stability; the builder-facing number must be dimensionless |
| ** #501** | open | Medium | M | Nothing quotes a yaw margin, and a fin reads as zero stability | the shipped fin contributes EXACTLY 0.0 to pitch SM, so a plane with no vertical surface prints the same margin |
| ** #513** | open | Medium | S | The neutral point quotes a lifting surface's MOUNT, not its aerodynamic centre | the neutral point quotes a surface's BOLT, not its aerodynamic centre - and no part data says where the chord is |
| ** #499** | closed | - | S | The static margin only exists in a debug log, not in the builder | landed: CLa/SM put in front of the builder (VAB row + SURFACE window), which is what made #500/#507 binding |
| ** #492** † | closed | - | M | let the player set TRIM on each part from the flight part window | landed per-part trim, and states the harder fact: no surface pitching moment, so alpha = 0 is the ONLY pitch equilibrium |
| ** #603** | open | Medium | S | A control surface that is already at its stop has no room left for its trim | command and trim spend the SAME travel currency, so a surface at its stop silently loses its trim mid-manoeuvre |
| ** #658** | open | High | M | switching aero surfaces off still leaves a trimmed plate flying the hull | the Systems 'Aero surfaces' switch cuts steering, but a TRIMMED plate keeps flying the hull and no screen says so |
| ** #495** | closed | - | S | A surface's steering sign is re-decided every substep (trim makes it visible) | landed: a trimmed surface's steering sign was re-decided every substep and could flip in the middle of steady cruise |
| ** #509** | open | Medium | S | A steering part with no authority should be refused at load, not silently dead | a mis-oriented mount still gets full 20.1 deg of travel and delivers a SIXTH of its apparent roll authority, silently |
| ** #566** | open | Medium | S | The ailerons are mounted at the wing root, where they have no leverage | the skiff's ailerons are bolted to the fuselage at the wing root, where an aileron is worth ~7% of one at the tip |
| ** #588** | open | Medium | S | Longer wings halved the skiff's roll response and nothing quotes roll authority | a bigger wing bought +88% roll inertia and halved roll response; nothing anywhere quotes roll authority |
| ** #563** | closed | - | M | Planes cannot roll: no ailerons, no roll axis | landed: there was no roll axis and no ailerons at all - only the reaction wheel could bank the ship |
| ** #585** | open | Medium | M | A gliding plane trades speed for height for minutes before it settles | a glider trades 30 m/s of speed for 300 m of height for MINUTES; the polar is fine, the exchange is under-damped |
| ** #1136** | open | Medium | M | A winged hull turns itself upside down at 40 m/s, and its wheels cannot out-turn the air | at 40 m/s on the deck a winged hull walks its Up axis 1.00 -> -1.00, and its only authority is a 100 N m capsule |
| ** #482** | open | High | M | One second of full rudder throws the jet into a 100 deg side-slip | one second of full rudder = 100 deg of sideslip and it keeps swinging; the root cause is LAYOUT, not the rudder law |
| ** #551** | open | High | M | A fin can either weathervane or steer, never both: one plate, two laws | one plate cannot both weathervane and steer - the loader refuses `lift_area` + `control_area`, so a fin must be two parts |
| ** #787** | closed | Low | S | A parked hull reads a wild sideslip number because the yaw angle is undefined at broadside flow | a parked hull prints a wild Beta because the yaw-plane angle of an almost-broadside flow is undefined |
| ** #1225** | closed | Medium | S | The Beta readout says the wind is on the wrong side | landed: the Beta every readout printed was the opposite sign, because the axis passed as `right` was the pilot's LEFT |
| ** #452** † | closed | Medium | - | e2e 80 says the glider's AoA settles, but nothing in the case pins settling | case 80 promised a settling AoA and pinned only that the swing is BIG (that case later died with its premise) |
| ** #1240** | open | Medium | S | Holding against the air (Shift+Y) never turns a plane around, and never says so | air-retrograde asks for 1.4e6 N m against 2.4e3 it can spend, and sits 172 deg off target forever - a fixed point |
| ** #1242** | open | Medium | M | The air hold lets the hull sideslip on a slow cycle | the air-prograde hold leaves a bounded 0.6 deg, ~10 s period dutch-roll-ish cycle that neither law damps |
| ** #1325** | open | Medium | M | Air prograde dives a plane and air retrograde does nothing: the pair needs a yaw-only mode and a level-flight mode | Air prograde DIVES the plane (it drives AoA to 0) and Air retrograde does nothing; what the player wanted was level flight |
| ** #1288** | closed | Low | S | Air prograde/air retrograde autopilots - what are they for? | closed investigation: what are these two modes FOR? the answer grew into #1325 |
| ** #421** † | open | Medium | M | SAS wobbles ~2 deg while holding prograde during a TVC-class burn | SAS rings ~2 deg while holding prograde on a TVC-class ship - the pointing law has no derivative shaping |
| ** #678** † | closed | Medium | - | a dial for how fast the autopilot may swing the ship (coast, then brake) | landed: the autopilot turned as hard as the hardware allowed then braked; the 'ease into it' dial was added |
| ** #960** † | closed | - | M | Atmospheric ascents never get out of the air: the autopilot turns over at 4 km inside an 85 km sky | landed: the ascent schedule pitched 15-23 deg off the air through max q and spent 81.6% of the mission's dv on drag |
| ** #927** † | closed | High | L | Ascent autopilot v2 - launch from bodies with atmosphere | the ask that started the ascent work: get `mars_explorer_mk1` to orbit from Kerbin or Duna with the autopilot |
| ** #980** † | open | Medium | S | kFlatAir = 0.40 was swept against the datum-keyed schedule; re-sweep it | `kFlatAir = 0.40` was swept against a schedule that has since changed, so the shipped air term is un-tuned |
| ** #978** † | open | Low | XS | Kerbin's air column is 0.02% over the line where the autopilot's air term saturates | Kerbin's air column sits 0.02% over the line where the autopilot's air term saturates - and it is hull-specific |
| ** #569** † | open | Medium | M | The cruise start bed spawns the skiff falling, and its own up axis drifts 3 deg/s | the `flying-cruise` bed spawns the skiff already falling, and its own up axis drifts 3 deg/s |
| ** #693** | closed | Medium | M | Plane spawn bed sets airspeed from gravity, so the new Kerbin air spawns cruise tests 2x off trim | the bed set airspeed from circular speed (a GRAVITY number), so an air-profile change put cruise 1.9x off trim |

### Actuation and attitude authority

Half the 'the air is uncontrollable' tickets are really about who gets to turn the hull and how much.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #399** | open | High | M | A rocket cannot hold one degree of angle of attack: wheels lose to aero by ~20x | wheels lose to aero by ~20x: the affordable angle is q x \|sin AoA\| <= 134 Pa, i.e. 2.5 deg at peak q |
| ** #403** | open | High | M | A rocket that starts tumbling tumbles harder: aero torque saturates any actuator limit | give the ship 4x the wheel torque and the peak aero torque also 4x's - the disturbance scales with the limit |
| ** #425** † | open | High | L | One place decides how the ship turns: shared attitude intent + a single allocator | one intent channel, one capability model, one allocator - the shape every aero-authority ticket hangs off |
| ** #426** † | closed | Low | - | Rocket fin rings need computed deflections, not per-axis authored surfaces | landed: a ring of fins needs DEFLECTIONS computed from demanded torque, not per-axis authored surfaces |
| ** #1219** | open | Medium | M | Nothing bounds how fast a control surface can swing | nothing bounds hinge RATE: 18.01 deg in one 7.5 ms substep is ~2400 deg/s, which is why kill-rot feels like magic |
| ** #602** | open | Low | S | A hull at rest or in vacuum no longer throws its control surfaces (was: pad rig check) | a hull at rest or in vacuum no longer moves its plates, which quietly removed the rig check builders used |
| ** #670** † | open | Medium | M | A thruster pod's bells all sit at its centre, so a pod can hardly spin itself | a pod's RCS bells all sit at its centre, so its roll authority is ~0 - the root under #566 and #588 |
| ** #579** † | open | Medium | L | A reaction wheel never spins up: nothing in the game can run out of turning power | a reaction wheel never spins up: nothing in the game can run out of turning power |
| ** #420** † | closed | Medium | - | SAS does not discount authority when the stick already maxes the gimbals | landed: SAS did not discount the authority the stick was already occupying |

### Propulsion-airframe: jets, intakes, energy

The jet law is now energy-honest. What is missing is the air-side accounting, and any route upward.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #1206** | open | Medium | M | No air-breathing route to orbit: every jet stops at ~820 m/s, at any altitude | every jet stops at ~811-829 m/s at ANY altitude (`exhaust_velocity 550`) against 2426 m/s of Kerbin orbit |
| ** #1207** | open | Low | S | An inlet is a hole in the hull's frontal disc; the aero bill treats it as wall | `jet_intake_area` appears only in the ram term; the aero bill treats a nose inlet as solid wall |
| ** #1233** † | closed | - | - | A jet fan pushes air its fuel never paid for | the fan pushed air its fuel never paid for: 90 kN through 0.35 m2 wants 29.2 MW of a 51.6 MW fire |
| ** #1235** † | closed | - | - | Comments quote Jool's air as 2.0 kg/m3 and Eve's as 1.7; the columns resolve 0.19 and 3.56 | law comments still quote Jool 2.0 and Eve 1.7 kg/m3 where the shipped columns resolve 0.188 and 3.559 |
| ** #681** † | open | Low | M | the game's default air and the worlds' air are two copies of the same numbers | dry air exists twice, in `gas_mixes.py` and `atmo.h:dryAirMix()`, and nothing compares them |
| ** #636** † | closed | Medium | - | the gas mixes are typed twice, in two generators | landed: the gas mixes were typed in two generators under one name - two different skies |
| ** #630** † | closed | - | M | A planet says how heavy its air is, not what gases are in it | landed: a body said how heavy its air is, not what gases are in it - the authorship that gates whether a jet runs |
| ** #1234** | open | Medium | S | --exhaust-scale lets a jet outrun the energy cap #1206 just added | `--exhaust-scale` multiplies a jet's thrust OUTSIDE the energy cap #1206 just added, so the cap stops bounding |
| ** #1236** | open | Medium | M | Wide open, a jet hull yo-yos 2.5 km; only part throttle makes it fly a line | wide open a jet hull yo-yos 2.6 km: the thrust law pushes hardest in the phugoid TROUGH, exactly where the pump grows |
| ** #1332** | open | Medium | M | The XR-2 cannot hold altitude at a sane throttle: a 3.6 m/s glide at lever 0.4 | at lever 0.4 the XR-2 glides at ~3.6 m/s and never stops; the case now PINS that instead of describing it in prose |

### Parachutes

The thinnest theme in the backlog: one open ticket, and it is about staging UX, not parachute physics.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #1029** † | open | Medium | S | Auto-stage gives a parachute its stage's press, not one of its own | Auto-stage gives a chute the label of the stage it is bolted to instead of a press of its own, so the canopy opens on the debris |

### Atmosphere model: column, top, temperature, sound speed

Read as flight physics: what a hull at altitude actually feels, and whether the answer is defensible.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #682** † | closed | Low | L | every world's air ends after 10 scale heights, which leaves Venus a wall of air at 160 km | landed: the air ended at 10 scale heights by DISTANCE, which left Venus a wall of air at 160 km (q 99,829 Pa) |
| ** #683** † | closed | Medium | - | the air's profile assumes gravity never weakens, which thins the top of a small planet's air by 4x | landed: the column was weighed in uniform g, thinning the top of a small planet's air by up to 4x |
| ** #686** † | closed | Medium | - | Kerbin's air is 188 K and 66 kPa: a scale height is a surface temperature | landed: Kerbin's air was 188 K and 66 kPa because an authored scale height IS a surface temperature |
| ** #739** † | closed | High | M | air bodies author their sea-level DENSITY, so giving one a temperature silently moves its surface pressure | landed: giving a body a temperature silently MOVED its surface pressure - the trio lock's direction matters |
| ** #698** † | closed | Medium | M | Mars's air is a third too heavy, and its own fact sheet says so twice | landed: Mars's air is a third too heavy and its own fact sheet says so twice |
| ** #697** † | closed | Low | - | a raised sea leaves the air's weight anchored at the wrong sphere | landed: a raised sea left the air's weight anchored at the wrong sphere |
| ** #695** † | closed | Low | M | Uranus's air is 28% shallower than the fact sheet its air came from | landed: Uranus's air was 28% shallower than the fact sheet its own air came from |
| ** #705** † | closed | Low | M | Saturn's -21% air reading is our 1-bar datum against a sheet row that disagrees with itself | landed: Saturn's -21% reading is our 1-bar datum against a sheet row that disagrees with itself |
| ** #700** † | open | Medium | XXL | get the rest of the air catalogue to numbers we can defend, the way #686 did Kerbin | the XXL work order to do that pass for every remaining air body, with the giants table and q-at-top verdicts already measured |
| ** #701** † | open | Low | M | a gas giant's air gets thicker going down, and the loader can only grade upward | a gas giant's air gets thicker going DOWN and the loader can only grade upward: a Jool dive is one constant density |
| ** #704** † | open | Medium | S | the air band only measures a ceiling, so a world can pass it and be a drag wall 100 km lower | the q band measures only the CEILING, so a world can pass it and be a drag wall 100 km lower (Laythe 2.36 kPa at 70 km) |
| ** #702** † | open | Medium | M | the game's own world sheet lists air pressure and temperature, and nothing checks the air against it | `utils/ksp_bodies.csv` states pressure, air height and temperature ranges and nothing on the air side consults them |
| ** #706** † | open | Medium | M | nothing flies inside the air we just moved onto the giants | five giants' ceilings moved 100-170 km in one commit and no case flies inside the moved band (Uranus: 36.8 kPa of q) |
| ** #627** † | open | Low | S | A ship on rails keeps printing the air it left behind | a hull on rails keeps printing the air it left behind with a fresh `t=` - and `canRail()` rails a GROUNDED hull in air |
| ** #721** † | open | Low | S | the atmosphere key called 'thickness' is really the sky's headroom | the key `thickness` is the sky's headroom, not a thickness - and the atmosphere loader DEFAULTS unknown keys |
| ** #740** † | open | Low | M | the giants' air profile is fitted through a scale-height row that disagrees with the temperature row on the same page | the giants' profile is fitted through a scale-height row that disagrees with the temperature row on the same page |
| ** #782** † | open | Medium | S | Only planets get weighed against their fact pages, so a moon's air drifts unseen | only planets get weighed against their fact pages, so a moon's air drifts unseen |
| ** #632** † | closed | - | S | Above the air top some bodies still report an air temperature | landed: above the air top some bodies still reported an air temperature |
| ** #618** † | closed | - | S | under the sea the game gives you thick air, not water (#245 follow-up) | landed: under the sea the game gave you thick air, not water |

### Wind and moving air

Wind is one vector in one function now. Everything downstream of that - readouts, maps, targeting - is what is open.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #688** † | closed | Medium | M | the air never moves: there is no wind anywhere in the game | landed: there was no wind anywhere; the whole design is one air velocity read in `airRelativeVel` and nowhere else |
| ** #717** † | closed | Medium | S | the air moves on Venus and no readout says so | landed: the air moves on Venus and no readout said so |
| ** #773** † | open | Medium | S | A vertical wind is felt by the hull but invisible on the wind map | a vertical wind is FELT by the hull and invisible on the wind map - both passes take `hypot(x, y)` |
| ** #774** † | open | Medium | L | A wind feature drawn over a global row needs a jigsaw, not an overlay | one localised wind feature over a global row costs FOUR rows, because same-altitude overlap is refused |
| ** #775** † | closed | - | S | A wind column plus a spin rate can generate the latitude bands | landed: a wind column plus a spin rate can generate the latitude bands |
| ** #855** † | closed | Low | S | A wind latitude this file cannot read makes its band vanish | landed: an unreadable wind latitude made its band vanish silently rather than refusing |
| ** #861** † | open | Low | S | A wind latitude written outside the paren-after-a-speed shape is still invisible | two neighbouring text shapes (nested parens, a bound not sitting after the speed) still parse to nothing, bandless and loud-less |
| ** #884** † | open | Low | L | Targeting an air platform needs a wind-law target, not a Kepler one | targeting an air platform needs a wind-law target, not a Kepler conic - plus a ToF ceiling with no period to scale it by |
| ** #711** † | open | Low | S | a placed air bed never asks how tall the ground under it is | a placed air bed never asks how tall the ground under it is |
| ** #714** † | open | Low | S | the cloud deck drifts on a number nothing links to the wind | the cloud deck drifts on `CloudParams::drift`, a number nothing links to the wind |
| ** #712** † | open | Low | L | rails in the air: a platform that drifts with the wind | rails in the air: a wind-carried platform as a THIRD rail kind - the physics prerequisite landed, two blockers remain |
| ** #795** † | closed | Medium | S | Two same-sized wind bands that overlap get blended, and the loader allows them | landed: two same-sized overlapping wind bands got blended, and the loader allowed it |

### Ground, deck and hover (there is no ground-effect law)

Where the air meets the ground: parked hulls, ground rolls, gear load split, and the impulse wall.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #716** | open | High | M | dense air plus speed flings the hull: nothing caps an aero impulse | dense air plus speed FLINGS the hull (hs 1.8e13 m/s by t=0.8 s) - nothing caps an aero impulse against momentum |
| ** #770** | closed | High | M | A strong enough wind drags a landed hull along the ground, then calls it flying low | between 20 and 30 m/s of wind a slid hull crosses `kShipGroundSpeed` and the game calls it 'flying low' while it sits on the plain |
| ** #718** | closed | Medium | S | a hull on the ground now stands in a wind and nothing has checked that | landed: a hull standing or landing in a wind had never been examined - `applyAeroForce` has no grounded gate |
| ** #1193** † | open | Low | M | A parked hull leans into the wind: footpads hold the push but not the tipping it causes | stiction is sized on the LINEAR load only, so the wind's COUPLE goes entirely into the leg springs and the hull leans |
| ** #1328** | open | Medium | S | A parked plane swaps 3.5 kN of wheel load that the wind cannot account for | 5 m/s of wind moves 3.5 kN of wheel load across the mains while the whole hull feels 546 N - the arithmetic does not close |
| ** #1290** † | open | High | M | Why do airplanes roll when taking off from some runways? | 'why do airplanes roll when taking off from some runways?' - diagnosed as the crosswind component, readable off the first log row |
| ** #1293** † | open | Medium | M | A plane loses a wheel at 3 degrees of roll, so a ground roll has almost no lean room | a plane loses a wheel at 3 degrees of roll, so a ground roll has almost no lean room |
| ** #1323** † | open | Medium | M | How stiff a landing gear is depends on how much the hull weighs, not on how wide it stands | gear stiffness is sized from hull WEIGHT, not from the track it stands on: ~0.77 kN per degree per tonne, times the track |
| ** #953** † | open | Medium | M | A parked hull is held by damping, not friction, on its wheels | a parked hull is held by DAMPING, not friction - at near-zero slip the tire is a viscous coefficient set by the substep |
| ** #1254** † | closed | Critical | L | Airplanes flip when landing | the player-facing report: airplanes flip when landing; the attitude gates (1254-a/b) exist because of it |
| ** #1184** † | closed | High | M | Lander leg ship slides along the pad at 10x time accel | a lander-leg hull slides along the pad at 10x time accel |
| ** #1302** † | closed | Medium | S | The landing gear hangs 29 cm below its wing - the drawn strut slides instead of telescoping | the drawn strut slides instead of telescoping, so the gear hangs 29 cm below its wing |
| ** #70** † | open | Medium | M | Recovering in the first seconds of liftoff can delete a ship still in the air | `isGrounded()`'s 100 m band makes a hop apex or a 2.9 m/s glide read 'grounded', so Recover can delete a flying ship |
| ** #1312** † | open | Medium | M | Stowing a tall leg jumps the COM 0.22 m and cuts pitch inertia 25% per keypress | stowing a tall leg jumps the CoM 0.22 m and cuts pitch inertia 25% per keypress - the mass side of the authority budget |

### Rotors, propellers, autorotation

Nothing exists. `tea.py ls --state all --all --keyword rotor` returns 0 issues; `--keyword prop` returns only Kepler propagation and part properties; and `src/` contains no rotor, propeller or autorotation symbol (all 11 case-insensitive 'roto' hits are 7 `lastAeroTorque` and 4 `prototype`). The nearest neighbours are #426 (fin rings), #563 (aileron roll) and #712 (a buoyant platform). See section 3.

### Readouts and instruments: the aero data the player can see

The instrument set grew fast enough that most of this family is now about the honesty and closure of printed rows rather than their absence.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #511** | closed | - | S | A surface's readout axis is a build fact, recomputed every substep | landed: a surface's readout axis is a BUILD fact but was being re-derived every substep, and once with world vectors |
| ** #1090** | closed | Low | M | A body part's share of the ship's form drag is invisible: show the silhouette credit (visible m2, cd) in the part window | a body part's share of the ship's form drag was invisible; the per-part silhouette-credit row came from this question |
| ** #1113** | closed | Low | M | Part window: body parts get one Form row while surfaces get a full aero block -- merge the format | landed: body parts got one narrow Form row while surfaces got a full aero block - merge, and dash values never hide fields |
| ** #1098** | closed | Low | S | The part card's dashed Form row doesn't hold the live row's columns when a ship crosses the air boundary | the dashed Form fallback is not cell-width matched to the live row, so crossing the air boundary reflows the card |
| ** #1105** | closed | Low | M | A per-part law with no per-part readout: SideCdA/SideCp are ship-wide only | a per-part LAW with ship-wide readouts: you cannot see WHICH part is generating the crossflow push |
| ** #1138** | open | Low | S | SideCp prints no verdict word while FormCp and SM do | FormCp prints `(restoring)` while SideCp prints a bare number - and asks whether three per-lever verdicts can add up at all |
| ** #730** | closed | Medium | S | the air's work on each part is already computed; show it live and keep the peak | landed: the air's work on each part (D x v) shown live with a per-flight peak, chosen deliberately over a fake skin temperature |
| ** #732** | closed | Low | XS | A part can pay the ship's drag bill and print no row | a part can pay the ship's drag bill and print no row: the writer gates on `cda > 0`, the readers on `aeroValid` |
| ** #733** † | open | Low | S | A part's worst drag watts has nowhere to be read after the flight | the peak is wiped the instant the ship goes on rails, so the number you want AFTER a reentry is the one you just missed |
| ** #1118** † | open | Low | S | No case pins a drag-power PEAK beside dashed current (the outlives-the-coast rule) | no case pins a non-zero peak beside a dashed current figure, so the 'outlives the coast' rule is unpinned |
| ** #1117** † | open | Medium | S | ui/734 wing-card case flakes: 'at least 2 different figures' is timing luck | the wing-card case's 'at least 2 different figures' bound is physics/timing luck and flakes 1 run in 3 |
| ** #1115** † | closed | Low | S | The part-window dashed fallbacks have zero e2e coverage | landed: the part window's dashed fallbacks had zero e2e coverage |
| ** #485** | closed | - | S | F4 SURFACE window shows one AoA for every surface, not the angle each surface feels | F4 printed ONE AoA for the whole ship when every surface had already moved to its own alpha and its own q |
| ** #497** † | closed | Low | - | A wing's part window shows no angle of attack (only steering parts do) | landed: a wing's part window showed no angle of attack - only steering parts did |
| ** #1086** | closed | Low | S | Quick investigation: Why are aero stats only on airplane parts? | 'why are aero stats only on airplane parts?' - the source dive that opened the whole per-part readout family |
| ** #1089** | closed | Low | S | Quick investigation: What does the yellow HUD diamond show? | 'what does the yellow HUD diamond show?' - a user question that became #1091 |
| ** #1091** | open | Low | S | Nothing shows the ground track: Hdg is the nose, and wind drift has no bearing readout | nothing prints the ground track: Hdg is the NOSE, and wind bends a course that has no bearing readout |
| ** #694** | closed | Low | S | The skiff's L/D 8.6 design row is the one aero number no log can reproduce | the README's skiff L/D 8.6 is the one aero number no log can reproduce (the log implies 7.3) |
| ** #699** | closed | Low | M | The lift the log prints is not the lift holding the hull up | `\|L\|` is only the angle-of-attack part: it quoted 6042 N for a perpendicular force that was 5350 N |
| ** #1222** † | closed | - | - | The drag log's L= and Ld= count different forces | `L=` and `Ld=` count different sets of forces, so the row's own arithmetic does not close and readers think a force is lost |
| ** #1221** † | closed | - | - | The drag log's speed is over the ground, not through the air | `--drag-log`'s `\|v\|` is speed over the GROUND while every force on the same row came from speed through the AIR |
| ** #783** | closed | Medium | S | The drag log prints an air temperature the profile never gave | the drag log printed an air temperature the profile never gave, so every printed Mach was ~1.3% high |
| ** #560** † | closed | - | S | Some [drag] fields say they do not know, others just print a number | landed: some [drag] fields say they do not know and others just print a number |
| ** #1142** † | open | Low | S | The lifting-body case's tail rows sit on the print quantum: Ld=0.01, BodyCdA=+0.10 | the lifting-body case's tail rows sit ON the print quantum (Ld=0.01, BodyCdA=+0.10), so its pins fight rounding |
| ** #1239** | closed | - | S | A 947 case band is red on master: the hull's crossflow arm crept toward zero on two rows | a #947 case band went red because the crossflow arm CREEP toward zero, not because it flipped sign |
| ** #731** † | open | Low | M | an engine that is being worked hard should say so (load, not temperature) | an engine being worked hard should say so in LOAD, not temperature - the same 'load not state' choice as #730 |

### Heat, loads, structures and failure

Two XL features and one parked one - and note that the game still has no failure mechanic at all.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #553** † | open | Medium | XL | Nothing in the air gets hot: reentry has no heat and no plasma | nothing in the air gets hot: no plasma, no charred shield, no reason to care HOW you enter |
| ** #554** | open | Medium | XL | A wing can pull any load and never breaks: no structural limits, no max Q | a wing can pull any load and never breaks: no per-part rating, no max Q; flutter is named but explicitly not promised |
| ** #728** † | open | Medium | M | heat as a MECHANIC: per-part network, ratings, consequences -- parked; readouts split to #730/#731 | parked: heat as a MECHANIC (per-part network, ratings, consequences) - the readouts split out to #730 and #731 |

### Benches, pins and spawn beds: how any of this gets judged

The highest-leverage closed ticket in the backlog, plus the beds and pins every other argument rests on.

| # | state | prio | size | title (verbatim) | what it says |
|---|---|---|---|---|---|
| ** #1201** † | open | High | L | Twenty e2e cases fail on master even run one at a time | the e2e red list itself: #1239 removed the filter that hid it, and the 45 aero cases below are read against that background
| ** #1353** | open | High | - | Is our aerodynamics system fitted to a game where players can place parts arbitrarily | the open documentation question this report answers in part: the laws are part-shaped, the builder is free-form
| ** #655** | closed | High | L | no repeatable aero bench: a law change is judged by flying one plane | 'a law change is judged by flying one plane' - the sweep bench that gates #554 and every Stage-2 decision |
| ** #458** † | closed | High | - | Nothing checks that a plane can actually fly, so parts can change 4x unseen | nothing asserted ANYTHING about flight, so a 4x change in lift area moved no test at all |
| ** #586** † | open | Medium | S | a control surface can be authored inside its wing or fin and nothing complains | a control surface authored INSIDE its wing loads fine and stays silent; #570 fixed it by hand with nothing to keep it fixed |

## 3. What the tracker has no issue for

Each gap below is backed by an absence in `src/` (grep over the whole tree) or by a sentence in an existing ticket, not by physics opinion. Where it is opinion, it says so.

1. **Roll damping, and any roll analogue of the stability pair.** #487 lists it as an unexploited fix idea - "add the classic pitch/roll/yaw rate damping term (c * rate) at the surface" - and stays open; #501 asks only for the **yaw** margin; #588 asks for a readout, not a law - "nothing quotes roll/pitch/yaw rate for a build". `grep -c "pitching moment" src/` is 0, and the laws carry no rate-damping constant of their own - `drag.h:472` and `drag.h:2596` mention "#487's rate damping" only to say the Mach-corrected slope is shared so it "cannot carry its own constant"; the only rate coupling in the force is `localFlow`'s `omega x r` (drag.h:852), landed for surfaces in #483 and for the hull in #486. So there is no ticket for dihedral effect (CL-beta), roll-subsidence, or a quoted roll damping ratio - even though
#1258 already *measured* the first one as a probe ("main wings given dihedral `roll ±5` | diverges inside 5 s | 23.0 deg")
and closed #453 was about the geometry that would express it, not the force it produces.
2. **Hinge effectiveness, hinge moment, a stick that pushes back.** `tmp/aero/work_order.txt` states the law flatly: "No alpha term and no surface pitching moment => ALPHA = 0 is the ONLY pitch equilibrium for symmetric parts", and #492's body says the same. #1219 notices a control surface swings at ~2400 deg/s with no rate limit, but nobody asks what torque the air returns through the hinge. No ticket exists for control force per g, hinge moment, or a yoke that reflects the air to the player.
3. **Ground effect / ground cushion.** `grep -rni "ground effect" src/` is empty, and no issue in either state names it. (The five `cushion` hits are all suspension - `wheel.h:51`, "~0.29 m of nose cushion" - which is the strut, not the air.) The whole runway family - #1290, #1293, #1254, #1136, #1328 - treats the deck exclusively through the **gear**, so within a wingspan of the deck the air is unmodelled. That is the missing explanation candidate for "the plane rolls on the take-off roll" that #1290 had to attribute to crosswind alone.
4. **Rotorcraft, autorotation, hover by a lifting surface.** `python3 utils/tea.py ls --state all --all --keyword rotor` returns 0 issues; `autorot` returns 0; `grep -rn rotor src/` is empty - the only case-insensitive `roto` hits in the tree are `lastAeroTorque` and the word `prototype`. Contrast #712, filed as an explicitly "Speculative/design ticket" for a balloon platform - a helicopter has not been given even that courtesy.
5. **Propellers, disk loading, propwash over a wing.** 0 issues; the 10 `--keyword prop` hits are Kepler propagation, `propellant`, `propSpent`, `prop` and "propagates" - never "property". The only air-breathing law is `drag.h::jetThrust`, and its mass-flow model is a **duct**, not a rotor disk: `drag.h:2283`, "The air a duct this size actually moves [kg/s]. An ideal actuator disc sits in a". #1233 describes exactly what that is instead: "A 90 kN static fan through a 0.35 m2 intake is an ideal actuator disc accelerating ~645 kg/s of air". Blade-element props, pitch schedule, disk state in the climb, and the real high-lift mechanism of propwash over a wing all have no home.
6. **Camber, and flaps as aerodynamics.** `grep -c camber src/` is 0. `drag.h` names a flap twice, and only to tell the grouping what to do with it: "A flap sitting on a wing is in a system with liftArea > 0: the wing already lifts from that angle, so the flap must not." (drag.h:1798-1800) and "A plain flap hinged at the trailing edge touches in chord, so it merges with the wing it is part of." (drag.h:1830) - the code already assumes a flap is just another elevator part. No ticket asks for camber, or for a flap that changes CL_max rather than only the lift curve's offset.
7. **Sweep and taper.** The only aero-law mention anywhere is #555's trailing "Optional follow-ups, investigate later: sweep and taper e[ffects]" - never filed.
Closed #453 got the *geometry* expressible ("mounting incidence, wash, and a flipped or swept wing are physical rather than decorative"),
but nothing after it asks what sweep does to the slope or to the stall. The geometry to author it does not exist either: the part-mount comment says a mount "rolls a chord but cannot sweep it in plan view." (drag.h:746). #513 is nearest, and only notes that a chord-derived arm is "Wrong for a swept or tapered planform".
8. **Sideslip handling qualities as a whole.** The fin *force* is ticketed (#482, #508, #551) and the yaw *margin* is ticketed (#501), but #1242 observes the symptom and stops at a question: "a dutch-roll-ish wobble ... Worth knowing whether the loop is doing it ... or the airframe is (dutch roll with no yaw damper)". No ticket asks for a yaw damper, a coordinated turn, or rudder-aileron coupling. Adverse yaw appears only as an aside in a #566 comment ("this game's version of adverse yaw").
9. **Gusts, turbulence, a non-steady atmosphere.** `grep -c turbulence src/` is 0; the only gust mention in the tree is one clause of a comment at `src/vehicle.cpp:4635-4636`: "the per-surface flow still treats the air as uniform, and a gust model would be the thing that changes that, not this." Wind is steady rows keyed on alt/lat/lon (#688, #774), and that same comment (4632-4635) dismisses wind **shear** - Kerbin's co-rotation is "at most 1.5e-3 m/s of sweep at r = 5 m", the #688 profile's shear "0.015 % of q at 80 m/s". #1242's pitch limit cycle is therefore being chased in a world with no unsteadiness, and nothing has proposed adding any.
10. **Airframe flexing, washout, a planform that changes in flight.** The only deformable things on the aero/ground path are gear struts (#1323, and #1302's sliding-not-telescoping strut). #554 mentions flutter exactly once and hedges it ("investigate, do not promise"). A flexing wing would also break the silhouette cache's assumptions - #473 already shows the chart failing where the union *kinks* - and no ticket connects the two.
11. **Per-face heat and stress inputs, and the load path.** #1099 says a per-face Cp record "doubles as heat/stress input"; #1104 says of the hull's perpendicular crossflow that "none of those watts appear in any part's number", and that on the mars_ex ascent that hidden-side bill is ~3x the axial silhouette; #733 says a part's peak "has nowhere to be read after the flight". The inputs #553 and #554 would consume are individually open and unowned, and no ticket covers the load **path** through the mount graph that #554's "`|F|` on a mount" quietly assumes.
12. **Thrust-line pitch moment.** Nothing prices the moment of a thrust line that misses the CoM. #1236 and #1332 diagnose yo-yo and unavoidable sink purely through T/W and drag, and the moments in their logs are air-only. Engines can be bolted anywhere, so an offset nacelle should pitch the airframe and no issue says so. *opinion:* this is plausibly a bigger handling effect than several open trim tickets, and it is cheap - the thrust vector and the mount offset are already in hand.
13. **Interference beyond the tail pair.** #551 says it out loud - "Every 'tailplane + elevator' pair is an interference model we do not have, silently replaced by two independent plates" - but only for control pairs. Wing-body, nacelle-hull and canard-wing interference have no ticket, even though #1237's `unionA = A_front + 14.2 m2 x sin(AoA)` inflation is interference with numbers on it.
14. **The vertical position of the aero centre.** The log carries `CpL` (fore-aft) and `SideCp`; there is no up/down aero centre anywhere. #1328 needs exactly that and has to guess: "even letting the aero centre sit a metre above the COM, ~1.1 kN" against a measured 3.5 kN. Gear load split (#1328, #1290, #1293) and parked tipping (#1193) all turn on that lever. (#512's code note already concedes the along-flow component of the silhouette centroid is unrecoverable; the vertical one has never been written down at all.)
15. **A `q` / load-envelope readout of its own.** #554 lists "Report `q` (and `q*S*CL` per surface) on the HUD and in `--drag-log`; a Max Q mark on the ascent" as a step *inside* a feature-sized ticket, and #730/#733/#1090 built the watts readouts instead. No issue owns dynamic pressure as an instrument.

16. **Skin friction on a wetted area.** #558 names the missing law itself - a slender tank's real drag is "(or a skin-friction figure on its wetted area)"
    - and `grep -ric "skin friction" src/` and `grep -ric wetted src/` are both 0. #558's own fix is a slenderness-aware `FormCp`, i.e. pressure drag only;
    no ticket carries the friction half, and `reynolds` is likewise 0 in `src/`.

## 4. Dependencies visible in the tickets

Quoted, with the issue that says it.

- **#551** (comment): "Sequencing note: this is P2 of `tmp/aero/work_order.txt` - after #455's drag-bill fix, before #425/#426. #506 (deflected plate adds no shape), #507 (margin ignores induced bills), #508 (surface past the flow still pushes) and #482's root cause all resolve inside this law change." - five open tickets waiting on one law.
- **#555** (comment): "Sequencing note: pair this with #490's retune, and with #513/#500 (the margin readout is measured through this slope). It is P1 of `tmp/aero/work_order.txt`."
- **#555** (comment): "Landing this slope correction WITHOUT that grouping double-penalises a two-panel wing: the slope gets the half-wing's AR 2 AND the induced bill keeps AR 2 on twice the area. They should land as one change."
- **#513**: "Ordering: do it with #499/#507 (the margin readout is what consumes it) rather than as a lone law change, and note that #507 already says the SM formula ignores both induced terms - the lever error and the formula error should be fixed in one readable change, not two."
- **#507**: "Decide before #499 ships the verdict word: either (a) add the induced derivatives to the sum ..., (b) print a second number for it, or (c) state plainly in the UI that SM= is a lift-curve margin only."
- **#501**: "Blocked on a yaw law for surfaces? #450 says the aerodynamic yaw response is missing, so this may be the measurement half of that ticket rather than a separate one."
- **#508**: "Either way #503's deflection stall and this become one curve instead of two."
- **#1101**: "Deliberately deferred by the #947 author (2026-11-22): the ticket lands the missing force; lateral occlusion refines it. Do not block #947 on it."
- **#1109**: "Decide together with #513 (which arms move at all) -- same geometry question."
- **#1140**: "#1107 just found this class of error inside our own catalog, on the low side."
- **#553** (comment): "Now filed as #552 (the atmosphere model: layers, ideal gas, speed of sound). Note #554 is the cheaper sibling (per-part load ratings + max Q); the HUD and failure-event path should be designed once for both."
- **#1099**: "Not because the lift angle (parked as a rejected alternative in #1097 - read that body first)"; and "Do NOT build yet ... No heating/stress regime exists yet, and the blend needs tuning data we'd only gather once something reenters for real. Groundwork ticket, not next-work."
- **#704**: "#553 (reentry heat) and #554 (max Q / structural limits) will price a descent by the q profile, not by the edge."
- **#701**: "**#553 reentry heat.** Recovery temperature wants `T` and `rho` along the trajectory; below the datum both are frozen, so any heating profile there is wrong by construction rather than by tuning."
- **#716** (comment): "The follow-up ticket (#772) is the data work; it names this one as a pre-requisite, so if the impulse cap is going to be a rule rather than a clamp, now is the cheap moment to decide."
- **#712**: "Speculative/design ticket. Do not start it before #688." Then (comment): "Status after #688: the physics prerequisite is in, this is still blocked on the other two."
- **#884** (comment): "#1243 narrowed this: an air platform is now a row in the TARGET window ... Still open here: the weather half (where the platform will BE when you arrive)."
- **#929**: "Not a bug ticket: #816 is the report, this is the parked fix." And: "Whatever happens to this ticket, #682's 'a top at 10 scale heights is a distance rule, not a thinness rule' must not be answered by extending tops."
- **#1210**: "So `liftbody` is ABSENT from `DRAG_CD_SUP` on purpose (see the comment in `utils/art/gen_parts.py`): author both numbers or neither." - the supersonic anchors and body lift are one coupled change.
- **#1206**: "1. **`partCd` reads no Mach** (`drag.h:1926`, that is #635). Measured `Cd 0.351..0.376` flat from Mach 6.5 to 7.1." - the scramjet route is gated on #635. (The line ref is the ticket's; in the current tree `partCd` is `drag.h:2015`, and it still reads no Mach.)
- **#1233**: "So the same category of free ride #1206 closed is still open on the fan side, just smaller".
- **#1236** (comment): "A quarter of the bill this ticket's engine is fighting is a drag-law artifact (#1237)."
- **#1332**: "**Hull drag.** `Cd 0.44 x 5.6 m2` is ~25 kN at 141 m/s, i.e. bluff-body drag, not induced. Shape/`FormCp` work (#1203) attacks the same figure from the other side."
- **#1328**: "the load split is what decides which wheel goes first in #1290, and #953 (stiction) and #1323 (gear sizing) are both about to be tuned against a number wh[ich does not close]" - three open tickets tuned against an unexplained figure.
- **#1323**: "#1293 measures what that costs on a ground roll (20 kN moved across a 1.48 m track at 5 deg of tilt, with no lateral acceleration to pay for it). This ticket is the sizing rule itself, split out so #1293 can stay about the plane flipping."
- **#566**: "Or give wing parts trailing-edge NODES (same change as #565) and node-attach the aileron there: then the grouping's node edge also says 'this tab belongs to that wing' for free."
- **#586**: "#567 moves the wing's trailing edge (span 12 -> 14, chord 1.0 -> 1.2). The aileron `point` is authored as a ship-frame station ..., so a chord change silently re-buries it and every pinned case stays green."
- **#588**: "#566 is the open question about where on the span a pair belongs and what authority a surface should DECLARE rather than happen to have; #509 is the other".
- **#602**: "Blocked on #601 for pinning, not for shipping."
- **#655**: "`tmp/aero/atmosphere_flight_roadmap.txt` calls this its 0.2 and says the highest-leverage pair in the whole document is 0.1 (an honest stability readout) plus this. It called itself "the only Stage-0 item with no ticket" when it was filed - it is that ticket (0.2). Itscket." And `tmp/aero/work_order.txt`: "#655 NO repeatable aero bench ... it gates #554".
- **#482** (comment): "#486 (hull form drag answering to the flow at the cp) adds the rotation term to that 0.28 m arm, so it does add real yaw damping -- but it cannot add ARM. A fixed fin behind the CG is wh[at is needed]."
- Not a ticket, but project state that orders these - `tmp/aero/work_order.txt`: "**#340 goes before ANY reentry test** (#553 and #728 depend on it more than they look)."

## 5. Tickets a change to *which parts produce lift* would touch

The pinned numbers that move if `body_lift` stops being an experiment (#1336) and becomes a catalogue rule, or if the lift kernel's shape, area or arm changes. Numbers are as written in the tickets.

| # | the pinned thing that moves |
|---|---|
| #1336 | the trigger itself: "We have body lift implemented but it's not on any part." |
| #1097 | `test_aerosweep`'s refusal that "a fully exposed hull pays no crossflow normal force", and the `sin a cos a` kernel it pins |
| #1107 | `body_lift 0.65` against `drag_side 1.0` / `drag_forward 0.1`; best-glide closed form **1.03**, measured peak **1.0274** |
| #1140 | the pair guard's ceiling `body_lift / (2 sqrt(drag_side x drag_forward))`; the counter-example glide **4.74** with no wing |
| #1141 | the swept-CN table against a Newtonian plate (0.076 / 0.134 / 0.174 / 0.689 / 1.200 qS at 10 / 15 / 18 / 45 / 90 deg) and the peak **1.22 qS at 80 deg** |
| #1109 | the frozen-geometry error model: shipped **SM +1.19 vs +1.00 true** at 22 deg, **+0.20 vs +1.00** at 45 deg |
| #1111 | `lastBodyCpLever` and the recorded force position, to **~1e-3 m**, across a silhouette-chart HIT |
| #1110 | 3 of 6 per-node partition columns are dead weight: **24 bytes/part/node, ~4.6 MB, ~2.9k allocs at 200 parts** |
| #1108 | the VAB row's two spellings - `CLa 0.0 SM -` (pad) vs `CLa>0 SM +0.00` (flight) for `res/ships/liftbody.json` |
| #1142 | `flight/1097-a`'s tail rows: `Ld=0.01`, `BodyCdA=+0.10`, `max(cd) >= 0.9995` (true 0.9997); that tail floor already moved **0.5 -> 0.05** |
| #1203 | `FormCp -0.11..-0.06 -> +0.17 m`, **SM +0.55 -> +0.3122**, bench `buildStability(skiff)` CLa 168.0, level-flight arc 40.7..79.8 -> 18.1..111.1 m/s, sideslip 5.5 -> 15.8 deg |
| #1237 | the whole held-alpha polar from `e2e/aoa_polar.py`: body CdA **1.652 -> 2.550** (+54%) for the XR-2, +77% for `spaceplane`, +15% for `skiff_trim`; plus `FormCp` travel 4.72 -> 3.91 m |
| #1236 | `flight/1236-xr2-takes-off-and-holds-its-line`: tail altitude bands **379 m** at lever 0.4, 405 m at 0.6, and 2220 / 2656 m at 0.8 / 1.0 |
| #1332 | the re-pinned crest and floor (last good 2390.9 m floor, 3416.4 m crest) and the "~3.6 m/s glide at lever 0.4" claim the case now pins |
| #555 | its own before/after tables: speed 76.4..78.4 -> **78.6..99.0** m/s, altitude 6932..6997 -> **6594..6998** m, induced CdA 0.29..0.87 -> **0.06..0.36** |
| #556 | `flight/490` / `flight/492` `Induced= 0.44-0.45 m2`, of which #492 pins **0.184 m2** on the two elevator tabs |
| #503 | the induced-drag pins **1.31 / 1.31** in #490's and #492's benches, which were "riding on" the unstalled rudder |
| #567 | the design-point line in `res/ships/README.md` (span 14, chord 1.2, AR 11.7, wing loading 42 kg/m2, CL 0.41 at 76 m/s) |
| #570 | the wing AR measured **13% below** that design point, and the fix's payoff of **+0.04 L/D and -0.07 m/s of sink** |
| #557 | the airframe budget: form CdA **1.63 m2** (0.53 hull + 1.10 surface profile) + 0.45 induced, **L/D 2.8** |
| #694 | the README's **L/D 8.6 / 8.64** rows against the **7.3** the log implies - the number "every aero ticket is measured against" |
| #567 / #588 | `flight/563-roll-ailerons` now pins **0.92 / 0.90** on `Up` where it shipped **0.80 / 0.85** |
| #947 / #1239 | `flight/947-a-hidden-body-normal-force`'s band `-3.6 < sidecp < -1.2`, already broken once by a creep to -0.94 |
| #487 | `tests/test_drag.cpp::test_local_flow_sweep`'s droop block asserting `dM.w > 0` at a 30 deg mount (the shipped wing stalls at 0.35 rad and is zero at 40.1 deg) |
| #1136 / #1254 | attitude gates on ground runs: `1254-a`/`1254-b` `pitch > -35` and `abs(roll) < 25`, `1158-c` `nose[2] > 0.98`, `1184` `wnorm < 0.01` - all moved by a lift change |
| #693 / #569 | the `flying-cruise` bed's spawn speed (`0.0356 x` air-relative circular) and the resulting spawn/trim ratio 1.6x -> 1.9x in `flight/492` |
| #730 / #1090 / #1098 / #1113 / #1115 / #1117 | the part-card rows and their e2e pins (`ui/734`, `ui/1090-a`, `ui/1115-a`) - watts, `Form ... m2 visible cd drag`, and the dashed spellings |

Two practical notes. `tests/test_aerosweep.cpp` and `tests/test_drag.cpp` are where the lift laws are pinned mathematically, while `e2e/cases/flight/*` are where the consequences are pinned; #655's bench exists precisely so that a lift-coverage change can be argued from the first set instead of by re-recording the second. And #1336 carries no body beyond its one line - no pin, no bed, no acceptance criterion - which is why the table above is the real inventory of what that one line costs.

---

**Provenance.** Raw sweeps and body dumps used to write this are under `tmp/aero_inv/` (`all_issues.json`, `sweep.json`, `open_a/b/c.txt`, `closed_a/b.txt`); the theme data and emitter are `tmp/aero_inv/themes.py` and `tmp/aero_inv/gen2.py`. Grep evidence for section 3 was taken against `src/` in the working tree as of 2026-12-02.

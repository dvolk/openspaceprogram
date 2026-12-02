# Finding 01 — the aero force pipeline, end to end

Produced by a read-only `Explore` subagent on 2026-12-02, prompted to map every aero law in
`src/`, how it is applied, which parts participate, and what witnesses each law. Reproduced
**verbatim** (file:line refs are the checkable part). Treat as evidence, not as automatically
correct: any claim the report relies on gets re-checked against the file before it is quoted.

---

All paths under `/home/ubuntu/openspaceprogram/`.

## 1. Entry point and substep structure

- Declared `src/vehicle.h:2194`; defined `src/vehicle.cpp:4356` (`Vehicle::applyAeroForce(double h, const TerrainBody *star)`); returns at `src/vehicle.cpp:6086`.
- Sole caller: `src/tick.cpp:604`, inside the substep loop opened at `src/tick.cpp:563` (`n = substepCount(step, g.args.max_sub_step)` `src/tick.cpp:561`, `h = step/n` `src/tick.cpp:562`).
- Per-substep order (comment at `src/tick.cpp:598-603`, #426): `beginForceRecordSubstep` → `processGravity` → `powerTick(h)` → `applyControlForces(h)` (`src/tick.cpp:603`) → `applyAeroForce(h, g.sun)` → `applyGroundForces` → `lossTick` → `physics_tick(h)` (`src/tick.cpp:619`). Control-before-aero exists so the deflection the solver asked for is the deflection the air feels *the same substep*.
- Railed hulls `continue` before the appliers (`src/tick.cpp:583`) — no aero at all on rails warp; acknowledged "rails gap" at `src/tick.cpp:1268`.
- **Recomputed every substep**: everything. Early-outs in order: `drag_cd <= 0` `src/vehicle.cpp:4440`; `m_parent == nullptr` `4443`; `!atm.physical()` `4445`; radius `r <= 0` `4455`; `rho < kRhoFloor` (1e-15, `src/constants.h:170`) `4602`; `v2 <= 0` `4608`. Pass-start zeroing of all ship-level fields `4361-4398` and per-part columns `4405-4437`.
- **Cached across substeps**: (a) the silhouette chart `SilhouetteMemo` keyed only on flow *direction* (`src/drag.h:1372`), invalidated by generation bump (`src/drag.h:1511`) from `refreshAeroGeom` (`src/vehicle.cpp:2485`) gated by `aeroGeomFingerprint` (`src/vehicle.cpp:2437`) — called at `src/vehicle.cpp:4614`; (b) lifting-system grouping `groupLiftingSystems` (`src/vehicle.cpp:2592`, from `refreshAeroGeom` `2491`); (c) gear/leg groups `2509/2517`.
- Chart HIT (`src/vehicle.cpp:4948`) projects nothing. MISS runs the exact pass (`4953-4997`) plus up to `kSilFillNodes = 1` node fills (`4868`, `4963`). A MISS is never wrong; a HIT is only as right as its key (`src/vehicle.cpp:4932-4936`).

## 2. Aero kernels in `src/drag.h`

Air state: `atmoLevel` 87, `airDensity` 127, `airTemperature` 241, `airGravity` 265, `airPressure` 272, `soundSpeedFromT` 304, `airSoundSpeed` 317. Ground-coupling rung lives outside drag.h (`src/groundtemp.h:coupledAirTemperature`, used `src/vehicle.cpp:4588`).

| kernel | line | physical claim | documented regime of validity |
|---|---|---|---|
| `dragForce(a, cd, area, alt, v_rel)` | 335 | `F = −v̂·½ρcdA|v|²` | zero on any degenerate input |
| `aeroFrame` / `AeroFrame` | 380 / 366 | α conventional (+ nose above flight path), β (+ flow from pilot's right) | `betaValid` refuses flow within `kBetaIllCondDeg`=1° of hull up (`src/constants.h:209/216`); `right` must be pilot-right, not `shipRot[0]` (#1225, 355-364) |
| `flowDirection` | 410 | inverse of (α,β) → unit flow | exact except the ±90 rim, where tangents are ambiguous (chart stops at ±75 for the same reason) |
| `liftDirection` | 423 | ship-up projected out of the flow | zero on degenerate frame |
| `regimeMix(mach)` | 486 | 0 below 0.75, 1 above 1.25, linear between (`kTransonicMach`/`kSupersonicMach` 475-476) | written ONCE so `liftSlopeMach`, `waveCd` and the #635 cd anchors cannot unshare the band |
| `liftSlopeMach(cl, mach)` | 492 | PG `cl/√(1−M²)` ≤0.75; thin-airfoil `4/√(M²−1)` ≥1.25; straight join in absolute slope | PG is extrapolation past ~0.8; above the band the **authored cl stops mattering** (stated as a theory limit, 449-457) |
| `waveCd(t/c, mach)` | 562 | Ackeret `4(t/c)²/√(M²−1)`, zero subsonic, absolute addend | linear theory only; `t/c` capped at 0.3 (`kWaveThicknessLimit` 560); **cannot** hump just past M1; **never** applied to blunt-body hull cd |
| `liftCurve(cl, α, stallAngle)` | 587 | linear to stall, cosine droop to 0 at 2×stall | one authored stall angle at every Mach — a known wrong shape, tracked as #633, pinned as deliberate in `tests/test_drag.cpp:1973` |
| `liftForce` | 602 | `q·S·CL(α)·liftDir` | — |
| `partAero` / `PartAero` | 772 / 766 | surface's own α and liftDir out of its mount | mount can tilt/roll a chord, **not sweep it** (attachSurface constraint, 758-761); NaN flow refuses (779-783) |
| `liftSlopePerQ` | 822 | dL/dα_ship per unit q, by rotating the flow and re-asking the law | centred ±eps/2 (kink at stall peak); only magnitude differentiated — liftDir swing is 2-4% of slope and none of the margin; analytic slope deliberately avoided |
| `localFlow` / `LocalFlow` | 852 / 846 | flow at a point = `vrel + ω×r`, own `q` | frame of ω must match frame of vrel (all S) |
| `flowMach` | 866 | `|vp|/a` | surface Mach for A5/A5b |
| `flowPlane` 885, `projectHull` 905, `projectPartHull` 946 | — | Andrew monotone-chain convex hull of projected verts, in ONE shared plane | output **convex by construction**; `unionProjectedArea` only correct for convex rings (901-903); one shared plane is mandatory for unioning (#463) |
| `polygonArea2` 961, `polygonCentroid2` 980, `silhouetteCpOffset2` 1031, `silhouetteCpPointS` 1026 | — | where a part's area pushes vs its bolt (#512) | point-symmetric-about-mount → exactly 0; **along-flow component unrecoverable** — ~0.1% shipped, ~10% for a 4 m plate at 1 rad/s (1017-1024) |
| `forEachSilhouetteSlab` 1080, `unionProjectedArea` 1192 | — | exact vertical decomposition; slab-midpoint rule is exact, not a sample | edge-pair work per direction → cache-node time only; quadratic in part count |
| `SilhouetteBill` 1261 + `silhouetteBill` 1268 | — | each silhouette strip credited to exactly ONE part (upwind-most by `depth`) → credits are a partition of the union | `depth` is one scalar per part: exact for stacked rockets, **a choice** where depth ranges interleave (1240-1244); ties broken by polygon index (1289-1296) |
| `SilhouetteMemo` 1372 | — | **31×31** nodes (`kSteps` 1378) over ±75° in **both** α and β (`kHalf` 1390, `kStep` 1392); bilinear between 4 nodes; lazy fill; generation invalidation; `fold` 1535 exploits the atan2 fold | rim beyond ±75 refused (blend unbounded, `flowDirection` ambiguity); worst in-chart error 8.3% where the union JUMPS as a part slides in/out of shadow (#473); coefficient is a ratio of interpolations so it jumps harder (1363-1370). Columns: `area, cdNum, cdNumSup, cpNum[3]` + per-part `partVis, partVisCd, partVisCdSup, partProj, partCp[3]` (1402-1467) |
| `inducedCd(cl, span, area, oswald=0.8)` | 1762 | `CL²/(π e AR)`, `AR = span²/area` | span must be the **system** span, not a panel's (#556) |
| `classifyLiftingSystems` 1838 | — | co-planar panels merge into one wing (align cos 0.9397 = 20°, touch 0.01 m + 2% sagitta, `bridges` = fuselage width) | runs at geometry rebuild, not per substep; a gap no structure fills is two wings |
| `isAeroSurface` | 2007 | `lift_area>0 \|\| control_area>0` | the one predicate for body-vs-surface; loader refuses both (`src/shipdef.cpp:937`) |
| `partCd` (4-arg) 2015 | — | `cd_side(1−c²) + cd_fwd·max(c,0)² + cd_back·max(−c,0)²` | convex blend, hits each anchor exactly |
| `partCd` (8-arg, regime) 2041 | — | same blend per anchor set joined by `regimeMix` | **NO LIVE CALLER** — exists to state the linearity the cache relies on; `tests/test_drag.cpp` pins it against the two-step path |
| `mixAnchor(mix, sub, sup)` 2056 | — | one anchor across the regime join | used by #947 (no cos to blend by — the sin lives in the geometry) |
| `sideStripCdA(hx,hy,hz,dhatPart)` 2079 | — | lateral box strip `4hz(hy|dx| + hx|dy|)` = `2 L D sinα` | sin is IN the geometry — caller must not multiply another; box cost: round body bills up to √2 too much on a diagonal cut; `meshHalfSpan` symmetrises off-centre meshes, inflating further (filed) |
| `bodyLiftCdA(cl, cosA, visible)` 2111 | — | `cl · cos(a) · visible` | pressure force, needs flow on material; invariant to axis inversion (flips cos and â together); not a 3-point blend, not a surface law — never enters Induced or #730 watts |
| `bodyLiftForce` / `BodyLiftF` 2131 / 2126 | — | `q · â × bcda`, magnitude `q·cl·visible·sin a·cos a` | zero axial, zero broadside; direction ⊥ **flow** (unlike #947's ⊥ **axis**); post-#1106 grouping equals pre-#1106 to print precision, not bit-for-bit |
| `bodyLiftSlopePerQ` 2170 | — | d(force)/d(hull α) per unit q, finite-differenced (eps 1e-3) | **two first-order terms deliberately FROZEN**: `d(visible)/dα` and `d(cp)/dα × F`. Frozen-geometry slope, not the full law; readouts must not treat it as exact |
| `surfaceFormCdA` | 2196 | plate meets flow three ways: chordwise profile cd on planform, out-of-plane planform as flat plate, spanwise edge `t×c`; weights are squared cosines summing to 1 | #559 split of #455; deliberately no α-linear plate term on top (induced charges turning the flow once); a part authored with thickness along Z silently reads as the pre-#559 over-charge (`src/shipdef.h:257`) |
| `controlForce` 2232, `controlCl` 2240, `controlCommandFrac` 2257 | — | deflection through the **same** `liftCurve` a wing uses | no default `stallAngle` argument, deliberately; loader refuses travel ≥ 2×stall |
| `controlRigLever` 2510, `controlDeflectionSign` 2515, `controlDeflection` 2550 | — | rig sign/degeneracy from the MOUNT (`mount[1]`), not the live flow (#495) | degenerate test `|lever|² ≤ 1e-12 |ri|²` — geometry, not strength; assumes det +1 rotation |
| `hingeSlew` | 2580 | hinge travel time: `rate·h`, never past target (#1219) | `rate<=0`/`h<=0` hold position |
| `surfaceTorquePerRadian` | 2624 | N·m/rad actuator row for `actuators.h` | LINEAR slope (no stall droop) and the **COM's q**, not the surface's — both stated |
| `surfaceReadoutFrame` 2656, `surfaceAlphaDegForReadout` 2696, `formatAlphaDeg` 2748, `controlSurfaceVisualRot` 2773 | — | readout only | build-fact axes asked once per pass so a 45° mount doesn't change its mind with attitude |

**Jet laws** (`src/drag.h`): `jetIntakeGate` 2278, `jetAirRate` 2291, `jetStreamThrust` 2302,
`jetStreamPower` 2315, `jetPumpWakeSpeed` 2324, `jetChemistryWakeSpeed` 2349, `jetBurnCap` 2371,
`JetBound`/`jetBoundName` 2420/2429, `JetS` 2440, `jetEngine` 2447 (+ profile overload 2490),
`jetThrust` 2478/2490. One stream, one wake speed `w`, four ceilings (nozzle / machine / sky /
fuel line), smallest wins; identities close exactly. Explicitly excluded (2398-2403): burnt mass
in `mdot`, inlet thermal choke & spillage (#1207), and the **reverse case as drag** — past `v_e`
an engine stops pushing rather than braking. They run in `Vehicle::ApplyThrust` (`src/vehicle.cpp:8771`; `jetEngine` at `8806-8808`, the
result stored on the part as `armedThrust` at `8838`), in `partThrustCeiling` (`8548`) and in
`producedThrust` (`3974`, which calls `jetThrust` at `3987`) — **not** in `applyAeroForce`.
`applyThrustForce` itself (`4104-4187`) applies the already-computed `p->armedThrust` (`4158`)
and contains no jet kernel.

**Hover / ground effect**: **there is none.** No `groundEffect`/hover law exists anywhere in
`drag.h`, `vehicle.cpp`, `atmo.h` or `constants.h` (only unrelated prose at
`src/vehicle.cpp:4193`, `src/constants.h:239`). Air density is a pure altitude profile; a hull a
metre off the deck and one at 5 km in the same air bill identically.

**Aero damping — explicit answer**: **there is NO pitch/yaw/ROLL aerodynamic damping law in the
game.** No `−k·ω` term exists; there is no Bullet damping either (`setDamping`/`angular_factor`
match nothing in `src/`). Damping is entirely **emergent** from substituting the local flow
`vrel + ω×r` into otherwise rate-free laws:
- Hull form drag answered at the **cp's** local flow — `src/vehicle.cpp:5122-5123`. Doc: this "was the only damping they could ever have had, and they had none"; the sweep opposes rotation for either lever sign, and the sign only decides the AoA half (`src/vehicle.cpp:5106-5120`).
- #947 crossflow normal force at each part mount (`src/vehicle.cpp:5409`) — "a distributed normal force finally damps that swing the way fins do" (`5246`).
- Surface form drag at each surface mount (`src/vehicle.cpp:5543`), gated only on `lf.vp2 > 0` (`5508`).
- Lift loop's per-surface `ω×r` (`src/vehicle.cpp:5668`) — documented as three behaviours: damping below stall, **pumping inside the deep-stall droop**, and exactly zero past 2×stall (`src/vehicle.cpp:5665-5680`, #487).
- Chute harness sweep (always had it; the sweep *is* the harness damping, `src/vehicle.cpp:5610-5614`).
- A neutral control surface produces **no force however the airframe swings** — the gate is `cmd == 0.0 && p->controlHinge == 0.0` (`src/vehicle.cpp:5800`), so fins add no rate damping until the solver asks for travel. Since #1219 a plate still travelling home does bill rate-coupled force.
- Roll damping in particular: only wingtip `ω×r` through `localFlow` + `surfaceFormCdA` edge share, plus differential lift. Nothing roll-specific; `tauR=` was added to the log precisely because this was unreadable (`src/tick.cpp:1629`).

## 3. Where forces are applied (and the #1106 arms)

Every force goes through `ApplyForce(hull, r, F)` with `r` measured from the compound COM; the
moment is also accumulated locally into `lastAeroTorque`.

| force | application point | line |
|---|---|---|
| Hull form drag | **centre of pressure**, not COM | `src/vehicle.cpp:5127` (cp from `bill.cpNum / A_ship` at `5040-5041`) |
| #947 crossflow normal | part **mount** (deliberately not moved — #513's family decision, `5313-5315`) | `5409` |
| #1097 body lift | part's **PROJECTED CENTROID** `aeroSilPartCp[i]/vis` (#1106), with the flow sample moving too | `5337` (arm at `5329-5331`) |
| Surface form drag | surface mount | `5543` |
| Parachute | canopy anchor `partPosS + localRot[2]*chuteCanopyOffset` | `5624` |
| Lift | surface mount | `5735` |
| Control deflection | surface mount | `5953` |
| Induced | sample's mount | `2705` (`applyInducedDrag`) |

Centre-of-pressure arms: `lastCpLever` `src/vehicle.cpp:5042`; `lastFormCpLever` (CdA-weighted
hull + surfaces) `5592`; `lastSideCpLever` `5423` (floor 1e-9 m²); `lastBodyCpLever` `5426`
(floor on `|BodyCdA|`). #1106 stores `visible × cp` products (not centroids) in the memo
(`src/drag.h:1449-1467`) so the blend stays linear and `Σ vis_t·cp_t == cpNum` — algebraically, not bit-for-bit
(sum order); `tests/test_drag.cpp:3741-3742` pins it to 1e-12 relative.
Along-flow component of every cp is unrecoverable from a projection and stays with the mount
(`src/drag.h:1017-1024`). Spurious-torque cancellation from the compound COM offset:
`src/vehicle.cpp:6082-6085`.

## 4. Which parts participate — the rules

The single deciding predicate is `isAeroSurface(lift_area, control_area)` (`src/drag.h:2007`):
**a part is charged as a BODY or as a SURFACE, never both.** Enforced at load
(`src/shipdef.cpp:937`), and `body_lift != 0` is refused on a surface (`src/shipdef.cpp:946`).

- **Body/hull pass** (`src/vehicle.cpp:4754-4809`): requires `p->body != nullptr` **and** `!p->body->hullVerts.empty()` (4755); skips stowed gear/legs via `gearHidden(p)` (4761, defined `src/vehicle.cpp:2526`); skips aero surfaces (4766-4768).
- **Surface pass** (`src/vehicle.cpp:5495-5501`) and **lift loop** (`5644-5647`) and **control loop** (`5758-5761`, `isControlSurface()` = `control_area>0 && max_deflection>0`, `src/shipdef.h:614`).
- **Hull verts** come from the Bullet convex shape, not the mesh: `captureHullVerts` (`src/physics.cpp:353-368`) → `Body::hullVerts` (`src/body.h:60`). Silhouette matches the collider by construction.
- **Every way a part is silently excluded**:
  1. No `Body`/no convex hull (4755) → invisible to the union.
  2. `gearStowed && (isGearWheel() || isLeg())` (4761, #1305). The chart is bumped separately because the fingerprint cannot see a latch (`setGearStowed` `src/vehicle.cpp:2563-2570`); stowed gear still keeps its **mass** folded onto a host (`rebuildCompound` `src/vehicle.cpp:2226-2248`) and `gearParts`/`legParts` stay complete (`src/vehicle.cpp:2507-2515`, `2522-2525`).
  3. `lift_area>0` or `control_area>0` → out of the union, charged on its declared planform instead (4766-4768 + `src/drag.h:1995-2005`).
  4. `p->def == nullptr` → **still projected, but at `cd = 0`** (4779, 4787) and `continue` before side/body-lift/jet (`5270`). It contributes area at zero coefficient — a real silent exclusion.
  5. Fuel links never become `Part`s at all (`src/vehicle.cpp:44-53`); contained crew/cargo live in `contents`/`seats`, not `parts`.
  6. Occlusion: the strip partition credits a hidden body **nothing at all** (`src/vehicle.cpp:5216-5224`) — the exact hole #947 then re-bills as crossflow.
  7. Lateral occlusion (asparagus bundles shielding flanks sideways) is **knowingly unmodeled** (`src/vehicle.cpp:5262-5265`).
  8. Undeployed chute: only `chute == ChuteDeployed` bills (`src/vehicle.cpp:5601`); the canopy is not a collider (`5597-5598`).
  9. A surface whose mount has no usable lift axis (`partAero` refuses) lifts nothing (`5697`, `src/drag.h:772-786`) but still pays form drag (#732, `src/part.h:141-150`).
  10. A control rig whose zero-alpha push line runs through the pivot is asked for **no travel** → no force, no induced bill (`src/drag.h:2560-2577`).
  11. Above `rho < kRhoFloor` or `v² ≤ 0` the whole pass returns before touching any part (`4602`, `4608`).
 12. `captureHullVerts` casts specifically to `btConvexHullShape` (`src/physics.cpp:357-358`), so a part whose collider is **not** a convex-hull shape gets no verts at all and silently drops out of the union.

## 5. Stability readouts: flight vs build

**In flight** — `LiftSlopeSum npSum` (`src/vehicle.cpp:5643`) accumulates each lifting surface's
`liftSlopePerQ` (`5729`), then merges `hullSlope` (`6067`) — the #1106 hull-part accumulation from
`bodyLiftSlopePerQ` (`5363`, declared `4880`). Published to `lastLiftSlope` `6071`,
`lastStaticValid` `6075`, `lastStaticMargin` `6077`; dash rule `src/drag.h:697`
(`dlabs > 1e-9 && |dl| >= 0.1·dlabs`); `slope()` 720, `point()` 724, `margin()` 736. UI mirror at
`src/gameui.cpp:3320-3344`.
Leaves out (stated at `src/drag.h:620-646`): control-surface deflection terms; hull **form drag**
weathervane (that is the separate `CpL=`/`FormCp=` lever); induced drag's pitch dependence
(including a held tab's `δ²` trim bill at its own mount); the hull's own `d(visible)/dα` and
`d(cp)/dα`.

**At build time** — `buildStability` (`src/shipdef.cpp:2540`, declared `src/shipdef.h:1079`, used
`src/gameui.cpp:9465`).
Leaves out: **only surfaces** — it never reads `body_lift` (`src/gameui.cpp:3326-3328`), so an
all-hull build dashes on the pad; uses `def->cl` **uncorrected** — no Mach, no air, no speed
(`src/shipdef.cpp:2573-2578`); one fixed flow (straight ahead, `nose = +Z`) at
`src/shipdef.cpp:2580-2583`, so no sideslip and no hull union at all; COM from `partLoadMass`
with tanks seeded full and `occupantMass` folded at seats (`2544-2566`) — not the flown COM; no
form-drag lever, no CpL.

## 6. The `--drag-log` row (`src/tick.cpp:1334` onward)

| field | line | source |
|---|---|---|
| `t` | 1333 | `g.time` |
| `alt_asl` | 1333 | `lastDragAlt` (`vehicle.cpp:4458`) |
| `rho` | 1333 | `lastDragRho` (`4465`) |
| `\|v\|` | 1333 | live `GetVel()` at print time — **not** the speed any force used (#1221) |
| `\|F\|` | 1333 | `lastAeroForce` (`6029`) |
| `\|L\|` | 1333 | `lastLiftForce` (surface lift + control deflection only, `6057`) |
| `L_up`, `Up` | 1333 | `lastLiftVert` `6058`, `lastUpVert` `4673` |
| `\|tau\|` | 1333 | `lastAeroTorque` `6060` |
| `Cd`, `A` | 1333 | `lastDragCd` `5036` (regime-mixed, raw — `--drag-cd` NOT folded), `lastDragArea` `5002` |
| `AoA` | 1336/1351 | `lastDragAlpha` valid-gated `4687` |
| `Chute` | 1333 | `lastChuteCdA` `5630` (effective, limiter-clamped area) |
| `Induced` | 1333 | `lastInducedCdA` `2707` |
| `Beta` | 1356 | `lastDragBeta`, dashed on its own stricter floor `4695` (#787) |
| `CpL` | 1370 | `lastCpLever` `5045` |
| `CLa` | 1399 | `lastLiftSlope` `6071` |
| `SM` | 1401 | `lastStaticMargin` `6077`, dashed by `lastStaticValid` |
| `Profile` | 1424 | `lastSurfCdA` `5549` (surfaces' shape bill incl. wave) |
| `FormCp` | 1443 | `lastFormCpLever` `5592` |
| `T,p,a,Mach` | 1487 | `lastAirT/P/A/V` `4477`, `4479`, `4480`, `4593` — dashed when `lastDragRho == 0`; `T/a` are the **coupled** pair while `p/rho` stay on the profile (#783 open) |
| `Ld` | 1515 | `lastFlowLift/lastFlowDrag` `6040-6041`; dashed when air is pushing not holding (`vehicle.h:963-965`) |
| `SideCdA`,`SideCp` | 1556 | `lastSideCdA` `5412`, `lastSideCpLever` `5423` |
| `BodyCdA`,`BodyCp` | 1558 | `lastBodyCdA` `5347` (sin folded in), `lastBodyCpLever` `5426` |
| `JetA` | 1576 | `lastJetCaptureArea` `5436` — exposure only; nothing bills on it yet (#1207/#1236) |
| `tas`,`FlowL`,`FlowD` | 1603 | `lastAirV` `4593`, `lastFlowLift/Drag` `6040-6041` (#1221/#1222; `√(FlowL²+FlowD²) == \|F\|`) |
| `tauR`,`tauP`,`tauY` | 1629 | `lastAeroTorque` on `attitudeBasis()` = [port, up, nose] |
| `Fright`,`Fup`,`Fnose` | 1649 | `lastAeroRight/Up/Nose` `6049-6051` (`aeroRight = -shipRot[0]`, `4664`) |
| `[ctrl]` | 1658 | `lastControlDeflections` `5925`, incl. `maxrate=` from `controlHingeRateMax` `5919` |

Also `[surf]`/`[surfinfo]` per-surface rows at `src/tick.cpp:1676-1766`.

## 7. Law → valid for → NOT valid for → witness

| law | valid for | NOT valid for | test witness |
|---|---|---|---|
| `airDensity`/layers (`drag.h:127`, `atmo.h`) | exponential shell + authored layer tables | anything below `kRhoFloor` reads "no air" while `inAtmosphere()` still says air | `tests/test_drag.cpp:69,128,354` |
| `dragForce` 335 | quadratic axial drag | no α, no Mach, no lift | `tests/test_drag.cpp:766` |
| `aeroFrame`/`flowDirection` 380/410 | conventional α/β | β near hull-up axis; the ±90 rim | `tests/test_drag.cpp:822,3890` |
| `regimeMix` 486 | one shared 0.75–1.25 band | nothing above M1's real hump | `tests/test_drag.cpp` (grep `regimeMix`), `tests/test_aerosweep.cpp` |
| `liftSlopeMach` 492 | PG subsonic; thin-airfoil supersonic | the transonic join's shape; `cl_max` collapse (#633) | `tests/test_drag.cpp:1973` |
| `waveCd` 562 | thin 2-D sections, zero lift, ≥0.75 | blunt bodies, hull cd, transonic hump | `tests/test_drag.cpp:2105`, `tests/test_shipload.cpp` |
| `liftCurve` 587 | symmetric section, soft stall | camber, Mach-dependent stall | `tests/test_drag.cpp:1919` |
| `partAero`/`liftForce` 772/602 | mounted incidence/dihedral/inversion | sweep in plan view | `tests/test_drag.cpp:1064,2413` |
| `liftSlopePerQ` 822 / `LiftSlopeSum` 647 | CLa/SM from the lift loop | control deflection, hull form drag, induced pitch, twin-pair cancellation | `tests/test_drag.cpp:1505`, `tests/test_stability.cpp:63,124,167,178` |
| `localFlow` 852 | rate-coupled flow at a point (= all damping) | gusts/shear; not a rate law | `tests/test_drag.cpp:1745` |
| `projectHull`/`projectPartHull` 905/946 | silhouette of a non-convex mesh | concave silhouette in the union | `tests/test_drag.cpp:2882` |
| `unionProjectedArea`/`forEachSilhouetteSlab` 1192/1080 | exact union of convex rings | non-convex rings | `tests/test_drag.cpp:2998` |
| `silhouetteBill` + strip credits 1268 | area/cd/cp over one area (#945) | interleaved depth ranges (credit flips with yaw) | `tests/test_drag.cpp:3097,3266` |
| `SilhouetteMemo` 1372 | direction-keyed caching, 31×31 ±75° | the ±75–90 rim; a jump inside a cell (8.3%) | `tests/test_drag.cpp:3587` |
| cp offset / `silhouetteCpOffset2` 1031 | in-plane arm from bolt to area | along-flow component (~10% on a big plate fast) | `tests/test_drag.cpp:3266`, `tests/test_aerosweep.cpp:1348` |
| `inducedCd` 1762 + `classifyLiftingSystems` 1838 | whole-wing AR | per-panel AR; ungrouped parts (`system < 0`) | `tests/test_drag.cpp:3907,4220`, `tests/test_aerosweep.cpp:432,480` |
| `isAeroSurface` 2007 | body-vs-surface split | — | **no witness** (no test file references it) |
| `partCd` 2015 / 8-arg 2041 / `mixAnchor` 2056 | attitude blend; #635 regime join | anything not a 3-anchor cd | `tests/test_drag.cpp:4008` |
| `sideStripCdA` 2079 (#947) | slender-body normal force on shielded parts | exposed parts (cancels); round sections on a diagonal (√2); lateral occlusion | `tests/test_drag.cpp:3929`, `tests/test_aerosweep.cpp` |
| `bodyLiftCdA`/`bodyLiftForce` 2111/2131 (#1097) | `sinα·cosα` body lift, opted-in hull only | any part without re-fitted drag anchors (#1107); Induced/watts | `tests/test_drag.cpp:3984`, `tests/test_aerosweep.cpp:883,1124,1188,1463`, `e2e/cases/flight/1097-a-wingless-lifting-body.txt` |
| `bodyLiftSlopePerQ` 2170 (#1106/#454) | frozen-geometry dF/dα | `d(visible)/dα`, `d(cp)/dα` | `tests/test_aerosweep.cpp:1278,1348` |
| `surfaceFormCdA` 2196 (#455/#559) | plate 3-way shape split | thickness-authored-on-Z parts; parts with no mesh (over-charge fallback) | `tests/test_drag.cpp:4153`, `tests/test_authority.cpp` |
| `controlForce`/`controlCl` 2232/2240 | deflection through `liftCurve` | hinge-effectiveness; travel past 2×stall | `tests/test_drag.cpp:2230,2795,2816` |
| `controlDeflection`/`controlRigLever` 2550/2510 | mount-decided rig, degeneracy | live-flow rig changes | `tests/test_drag.cpp:2524,2312` |
| `hingeSlew` 2580 (#1219) | hinge travel time | actuator lag in the control loop | `tests/test_aerosweep.cpp:537` (via `controlDefl`/`controlHinge`), `:1855` — **no direct unit pin** |
| `surfaceTorquePerRadian` 2624 | actuator-row authority | stall droop; per-surface q | `tests/test_actuators.cpp`, `tests/test_drag.cpp` |
| jet laws 2278-2490 (#1206/#1233) | one stream, four ceilings | inlet choke/spillage (#1207); burnt mass; reverse drag past `v_e` | `tests/test_jet.cpp`, `tests/test_thrust.cpp`, `tests/test_aerosweep.cpp:1732` |
| neutral-fin α term (`vehicle.cpp:5935`) | freestanding fin weathervane | a flap on a lifting system (double-count guard) | `tests/test_aerosweep.cpp:1945` |
| chute limiter (`vehicle.cpp:5619`) | CdA capped at `kChuteAccelLimit` | any real canopy dynamics | `e2e/cases/flight/150-chute-deploy.txt`, `151-chute-terminal.txt`, `152-chute-flip.txt` |
| aero damping (none) | — | pitch/yaw/roll rate damping as a law | emergent only: `tests/test_drag.cpp:1745`; roll: `e2e/cases/flight/1259-a-...roll-keeps-every-tyre-loaded-inside-the-strip.txt` (tyre law, not aero) |

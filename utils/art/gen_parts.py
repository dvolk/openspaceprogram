#!/usr/bin/env python3
"""Generate res/data/parts.json from the part meshes + physical constants.
Size (radius/height/volume) comes from the mesh; behavior is derived from that
geometry. Mass is DRY structure only -- propellant rides `capacity` + effectiveMass.
Source of truth for the committed JSON; --check verifies no drift."""

import argparse
import json
import math
import os
import re

import trimesh

from gen_out import REPO_ROOT   # the one spelling (utils/art is two levels down)

# --- physical constants (SI) ------------------------------------------------
EXHAUST_VELOCITY = 4400.0        # m/s, H2/LOX vacuum (Isp = 4400/9.81 ~ 449 s)
PROP_DENSITY = 133.0             # kg/m^3, 50/50 LH2 + LOX mixture by mass
TANK_DRY_DENSITY = 13.3          # kg/m^3, structural wall mass per tank volume
ENGINE_THRUST_PER_M2 = 50000.0   # N, thrust at radius = 1 m (scales with r^2)
ENGINE_MASS_PER_N = 0.01         # kg per newton of thrust (~100 N/kg)
# TVC (#415): a wheel-less rocket steers on thrust alone. The six hydrogen
# engines (chemical + orbital) gimbal +/-5 deg at 90 deg/s; the nuclear one
# does not.
ENGINE_GIMBAL_MAX = 0.0873       # rad (+/-5 deg)
ENGINE_GIMBAL_RATE = 1.5708      # rad/s (90 deg/s)
# Nuclear thermal: H2 only (no oxidizer), higher Isp, lower thrust, heavier.
NUCLEAR_THRUST_PER_M2 = 30000.0  # N, thrust at radius = 1 m (scales with r^2)
NUCLEAR_EXHAUST_VELOCITY = 9000.0  # m/s (Isp = 9000/9.81 ~ 917 s), ~2x chemical
NUCLEAR_MASS_PER_N = 0.03         # kg per newton -- reactor + shielding, ~3x chemical
HYDRAZINE_DENSITY = 100.0        # kg/m^3, monopropellant hydrazine (mono)
# RCS rings are authored, not scaled: a part declares its per-bell rating and its
# bells. A size-scaled rating implies bells on faces the part's own mounts
# occupy (#1120 removed the round inline pods that came with exactly that
# fiction). Reach is rcsReachableAlong() in src/rcs.h, never the installed figure.

# Jet (air-breathing), src/drag.h jetEngine: ONE stream of air at ONE wake speed w,
#     T = 1/2 rho A (w^2 - v^2)      burn = T (v + w) / 2 Q
# and w is the smallest of four ceilings, each an authored number in its own unit:
# the NOZZLE (exhaust_velocity), the MACHINE (jet_fan_thrust, gated by the intake
# density), the SKY (what its oxidizer can burn) and the FUEL LINE (propellant_rate).
# That is why these are authored as a set rather than picked: a fan rated above what its
# own duct and nozzle can throw becomes the binding ceiling silently, and a rate that
# cannot pay for the wake the nozzle promises caps the part mid-flight. Two of the four
# are therefore DERIVED here from the CLEANED intake, so a rounded mouth cannot leave a
# part bound by its own machine or its own fuel line:
#   jet_fan_thrust     = 1/2 * 1.225 * A * v_e^2 -- the machine reaches exactly v_e in
#                        the rating air (constants.h:kAirSeaLevelDensity) and no further;
#   propellant_rate    = JET_PUMP_PER_MOUTH * A -- the pump's power, Q * rate, covers the
#                        peak ask the nozzle ever makes. Holding w = v_e costs
#                        1/4 rho A (v_e - v)(v_e + v)^2, which peaks at v = v_e/3, so a
#                        pump at 4.0 kg/s per m2 of mouth is 1.38x that peak.
# tests/test_aerosweep sweeps every shipped jet over density x speed to keep that true.
# The mouth stays the one the parts always declared (0.35 m2 at radius 1 m, 11% of the
# part's own frontal disc): under one stream that number, not the fan rating, is what a
# hull feels. The 700 m/s nozzle on it gives the 2 m part 105 kN on the pad, 88.8 kN at
# 275 m/s and nothing at 700 m/s, burning 0.86 kg/s at rest and 1.01 at 275.
JET_EXH_VEL       = 700.0        # m/s, the real exhaust velocity (not a knob)
JET_INTAKE_PER_M2 = 0.35         # m^2, effective intake area at radius = 1 m
JET_PUMP_PER_MOUTH = 4.0         # kg/s of jetfuel per m2 of intake
JET_MASS_PER_M2   = 700.0        # kg, engine mass at radius = 1 m (~129 N/kg)

JET_FUEL_DENSITY = 70.0          # kg/m^3, jet fuel (separate resource from H2/LOX)

# Propeller (air, and no burn anywhere), src/drag.h propeller: ONE disc under TWO ceilings
# -- the blades' static push in the 1.225 kg/m3 rating air, and the watts the shaft can
# turn. Both scale with the disc, the way the jet's fan and mouth scale with the nacelle.
PROP_THRUST_AT_R1  = 6000.0      # N of static push at radius = 1 m (a 2 m disc)
PROP_SHAFT_W_AT_R1 = 150000.0    # W at the shaft at radius = 1 m
PROP_MASS_AT_R1    = 150.0       # kg of motor, blades and mount at radius = 1 m

MASS_DENSITY = {
    "capsule":        183.0,
    "reaction_wheel": 128.0,
    "adapter":        15.0,
    # A cap is a closed shell with the far end buttoned up. It was 192.0, denser
    # than a crew capsule, which put a 1.125 m tip at 3435 kg: more than the 2531 kg
    # engine it sits on, and 13.7 t of solid iron on a stack that carries four of
    # them (#951). A cap that houses a chute bay should say so the way `chute` does
    # -- a declared mass, not a density.
    "nose_cap":       25.0,
    # The slender cone family: same closed shell as a cap, one-third of it air.
    "nose_cone":      25.0,
    "cargo":          40.0,
    # A lifting body is thin structure -- cargo's shell density suits it.
    "liftbody":       40.0,
    "materials_pod":  60.0,
}

# A crew pod is more than the shell its mesh encloses: seat, harness, instrument panel,
# life support, hatch hardware and the drums inside it scale with the SEATS, not with the
# volume around them. #1171's volume basis priced the skiff's pod at 93.72 kg -- less
# than the 97.05 kg kerbal in it -- and the sample glider's balance point walked aft:
# static margin +0.55 -> +0.31 and its hull bill moved in FRONT of the COM, so under
# throttle the airframe diverges in pitch instead of weathervaning (#1203; hands off,
# even that hull holds 4 deg). Interim: one declared allowance on the pod the shipped
# airframes use, at the mass their aero bands were pinned against.
# READ THE NUMBER AS WHAT IT IS: 93.72 + 121.87 = 215.59 is exactly what
# capsule_r0.5h1.5 cost BEFORE #1171, and 121.87 = (pi r^2 h - V_mesh) x 183. So this
# restores a mass, it is not a measured bill for a seat and a panel -- it is the same
# bounding-cylinder interior #1171 took away, billed by name instead of by geometry.
# It also makes this the cheapest seat in the family (215.59/1 against capsule's 499.82/1
# and capsule_r2.25h4.5's 5693.28/6), which is the opposite of what an outfit allowance
# is for. The law -- per seat, acting at the seat, without double-counting the occupant,
# across all five pods -- is #1204.
POD_OUTFIT_KG = {
    "capsule_r0.5h1.5": 121.87,
}

CAPSULE_TORQUE_PER_M = 200.0
WHEEL_TORQUE_PER_M = 2000.0

# electrical (KSP-style EC): watts / watt-hours
# An electric actuator bills by the authority it can bring about, not by the housing
# it came in (#596): 0.5 W per N m of "torque" covers a wheel block (r1: 2000 N m ->
# 1000 W) and a capsule's built-in drums (r1: 200 N m -> 100 W) with one rule. The
# figure is per HOUSING, not per drum -- a #593 triad bills once (#593 left that
# convention alone; changing it would triple every shipped wheel's bill).
# What that figure MEANS, now that #648 bills by the delivered setpoint rather than by
# the switch being on: it is the housing's PEAK -- what the package costs with its
# busiest drum at full demand. So a triad steering one line at full throttle costs the
# figure above, one asking a quarter of its rating costs a quarter, and one idle costs
# nothing. Read it as per-drum instead and every shipped wheel's cost triples at full
# three-axis use, which is the choice #593 declined to make; the ambiguity was implicit
# there and is explicit here.
WHEEL_DRAW_WATTS_PER_NM = 0.5
RTG_WATTS_PER_M3       = 380.0    # W per m^3 (r1 -> ~300 W)
RTG_DENSITY            = 150.0    # kg/m^3, fuel + thermoelectrics + housing
# Solar panel (#1050): the part authors an APERTURE (m^2 of lit face) plus what its cells
# make of the light, never watts -- the watts need a sky, a direction and a shadow, so
# src/vehicle.cpp mints them. Mass is per m^2 because a panel's mass IS its area (#1455).
SOLAR_MASS_PER_M2      = 10.0     # kg per m^2, cells + substrate + frame + packaging
SOLAR_CELL_EFF         = 0.30     # of the light the face catches, the part that becomes current
BATTERY_ACTIVE_DENSITY = 1000.0   # kg/m^3, Li-ion pack bulk density
BATTERY_WATTS_PER_KG   = 200.0    # Wh/kg, modern space Li-ion (per kg of cells)
BATTERY_DRY_DENSITY    = 100.0    # kg/m^3, hull + BMS + wiring overhead
CAPSULE_LIFE_SUPPORT_W_PER_CREW = 100.0   # W per crew, constant (base capsule = 100 W)
CAPSULE_BATTERY_WH_PER_CREW     = 2000.0  # Wh per crew (~20 laptop batteries; base = 2 kWh)

WING_DENSITY       = 50.0     # kg/m^3, wing structure (skin + spars)
WING_CL            = 6.0      # lift-curve slope (per radian)
WING_STALL_ANGLE   = 0.35     # rad (~20 deg), where lift peaks + the flow stalls

RUDDER_DENSITY        = 50.0  # kg/m^3, control-surface structure (skin + spars)
RUDDER_CL             = 6.0   # deflection effectiveness (per radian)
RUDDER_MAX_DEFLECTION = 0.35  # rad (~20 deg), the travel limit
# Where a DEFLECTED surface stops biting. The loader reads the same "stall_angle"
# field for both jobs: incidence stall on a lifting part, deflection stall on a
# steering part (#494). A plain plate hinged into the flow peaks near 15 deg.
# It goes to nothing at 2x that, and max_deflection is below the zero, so the
# pedal never runs backwards on us.
CONTROL_STALL_ANGLE   = 0.26  # rad (~15 deg)
# Fraction of a control surface's footprint that actually becomes authority.
# Not a physical constant: it is the knob that keeps a fin's moment near the
# ship's own wheel budget (#399 asks for that ratio to come from the sim).
CONTROL_AREA_FRACTION = 0.5

# Per-type aerodynamic shape coefficients (src/drag.h partCd).
# drag = symmetric default; drag_forward/side/backward by how the part faces
# the flow (nose +Z / broadside / base -Z). Keyed by TYPE (shape family).

# Ten types share one Cd dict. Seven of them are the puck: a ~2.0 x 2.0 x 0.25 m
# cylinder (reaction wheel, battery, rtg, mono tank, decoupler, dock port, materials
# pod). Three are NOT -- barometer and thermometer are 0.05 x 0.5 m sticks, rcs_box a
# small cube -- and they ride along because a bluff box's numbers are not wrong for
# them either and their areas are tiny (0.05 m2 and 0.09 m2 broadside against the
# puck's 0.50). Read the argument below as being about the puck; DRAG_CD_SUP leaves
# the sticks and the cube out precisely because the puck's measurement says nothing
# about them.
#
# #1208: drag_side used to be 0.2, which is what a THIN plate is worth edge-on.
# That figure is small only because a thin plate's shadow edge-on is a hairline
# (thickness x span), and the silhouette law already does that part for us --
# it bills cdSide over the part's ACTUAL projected area, and this puck's broadside
# shadow is 0.50 m2 of blunt wall. A blunt body at zero incidence pays roughly one
# dynamic pressure of base suction behind it, so its own shadow is worth cd ~1.0
# PHYSICAL -- which is authored 0.9, billed back up to 1.08. Face-on stays authored
# 1.1 (1.32 billed, just under the 1.35 flat-disc cap below). Newtonian on the same
# mesh says 1.331 broadside, and #635
# gives that band its twin in DRAG_CD_SUP below -- the pair has to be decided
# together, because #947's crossflow reads the same anchor at every Mach.
DISC_CD = {"drag": 0.6, "drag_forward": 1.1, "drag_side": 0.9,
           "drag_backward": 1.1}

DRAG_CD = {
    "capsule":        {"drag": 1.0, "drag_forward": 0.35, "drag_side": 0.8,
                       "drag_backward": 1.3},
    # the one rcs part overrides this family by name -- a cube is not a disc
    "reaction_wheel": DISC_CD,
    "materials_pod":  DISC_CD,
    "barometer":      DISC_CD,
    # Same stick, same shape -- the thermometer reuses the barometer's mesh.
    "thermometer":    DISC_CD,
    "battery":        DISC_CD,
    "rtg":            DISC_CD,
    "mono_tank":      DISC_CD,
    "rcs":            DISC_CD,
    "decoupler":      DISC_CD,
    "docking_port":   DISC_CD,
    # blunt cylinder (tank / crate)
    "fuel_tank":      {"drag": 0.7, "drag_forward": 1.0, "drag_side": 1.1,
                       "drag_backward": 1.0},
    "jet_tank":       {"drag": 0.7, "drag_forward": 1.0, "drag_side": 1.1,
                       "drag_backward": 1.0},
    "cargo":          {"drag": 0.7, "drag_forward": 1.0, "drag_side": 1.1,
                       "drag_backward": 1.0},
    # #1097: the flat lifting-body hull. Edge-on is the low-drag case (the chord
    # runs with the flow); broadside is a flat plate at rest, so cdSide IS the
    # plate's normal-force coefficient: 1.0 x the ship's drag_cd 1.2 = 1.20, inside
    # the measured 1.17-1.28. #1107 fitted that against body_lift as a PAIR -- the
    # two anchors push the same hull 90 deg apart, so what has to land right is the
    # pair's best glide, body_lift / (2 sqrt(cdSide x cdForward)) = 1.03, a flat
    # plate's ~1:1. tests/test_aerosweep.cpp sweeps the shipped def and pins it.
    # forward 0.1 / backward 0.5 is not a claim that a symmetric plate flies better
    # one way -- it is the catalog's bluffer-base convention (the lee face sits in
    # the wake). But forward is HALF of the glide equation: that
    # closed form is body_lift / (2 sqrt(cdSide x cdForward)), so 0.65 was SOLVED
    # FROM 0.1. Streamline this def -- forward 0.05 buys the same plate a 41% better
    # glide -- and body_lift has to be re-solved with it, not left behind.
    # #1231 redrew the mesh as a chined hull (flat bottom, chined shoulders, 0.6 m
    # thick) and these anchors did NOT move, because the pair is dimensionless: cd is
    # per unit silhouette, and body_lift is a cl over the part's own visible
    # silhouette, so both halves ride whatever area the hull shows and their ratio --
    # the whole content of the pair -- is untouched. The areas themselves moved very
    # unevenly, which is what a chin DOES: head-on the hull shows 1.98 m2 where the
    # plate showed 2.00 (the chines reach out exactly as far as the plate's face did),
    # while belly-on it shows 8.8 m2 against the plate's 6.4. So the axial bill is
    # unchanged and the normal-force bill is a third dearer. The 2 m section is a
    # scaled copy, so it rides these family numbers for the area-cancellation reason.
    "liftbody":       {"drag": 0.4, "drag_forward": 0.1, "drag_side": 1.0,
                       "drag_backward": 0.5},
    "engine":         {"drag": 0.6, "drag_forward": 0.9, "drag_side": 1.0,
                       "drag_backward": 0.9},
    "orbital_engine": {"drag": 0.6, "drag_forward": 0.9, "drag_side": 1.0,
                       "drag_backward": 0.9},
    "nuclear_engine": {"drag": 0.6, "drag_forward": 0.9, "drag_side": 1.0,
                       "drag_backward": 0.9},
    # A shrouded duct: nose-first is a nacelle's 0.15. The BACK anchor stays blunt,
    # which is what a rocket ascent sees.
    "jet":            {"drag": 0.6, "drag_forward": 0.15, "drag_side": 1.0,
                       "drag_backward": 0.9},
    # The same nacelle mesh and the same bill (#1605): the disc hangs off the front of it,
    # and drag.h propeller() already bills the momentum that push is made of.
    "propeller":      {"drag": 0.6, "drag_forward": 0.15, "drag_side": 1.0,
                       "drag_backward": 0.9},
    "adapter":        {"drag": 0.2, "drag_forward": 0.9, "drag_side": 1.0,
                       "drag_backward": 0.9},
    # cone (apex = +Z): tip-first sleek, flat base blunt
    "nose_cap":       {"drag": 0.6, "drag_forward": 0.35, "drag_side": 0.9,
                       "drag_backward": 1.3},
    # The SLENDER cone (apex = +Z, h/r >= 2), which is the shape a nose actually is.
    # All three `nose_cap` meshes are h/r 0.50 -- 63 deg off the axis -- and measure
    # 1.597 nose-on, which is a wall with a dimple in it (#1211). At h/r 2 the same
    # base disc measures 0.397 and at h/r 3 0.198, so the family's whole claim is the
    # slenderness. Subsonic nose-first 0.15 sits between a smooth body and a
    # shoulder; the fitted supersonic anchors below carry the measurement.
    # The base is 1.1, NOT nose_cap's 1.3. The floor runs after the cap
    # (max(sub, min(phys/1.2, 1.35/1.2))), so an authored 1.3 becomes 1.56 physical at
    # every Mach (#1212) and inherits that error. At 1.1 the subsonic bill is 1.32 and
    # the supersonic floor holds the blunt end at exactly the 1.35 the same file calls a
    # real flat disc -- at the cap, not above it.
    "nose_cone":      {"drag": 0.6, "drag_forward": 0.15, "drag_side": 0.9,
                       "drag_backward": 1.1},
    "kerbal":         {"drag": 0.5, "drag_forward": 0.5, "drag_side": 0.9,
                       "drag_backward": 0.9},
    # thin plate (wing / control surfaces): chord along the part's own +Z, so
    # the flow along its chord is the low-drag case and spanwise is blunt.
    # #455: these four families are LIFTING/STEERING surfaces, so they are out of
    # the hull silhouette union (drag.h::isAeroSurface) and pay their planform x
    # this cd instead -- a PLANFORM-referenced profile cd, not the bluff-body Cd
    # the rest of this table authors. A smooth section is 0.006-0.013 there; 0.03
    # is a faceted plate, and it is what the yardstick airframe's L/D is currently
    # paid in (#490's second half re-derives that number rather than this one).
    # A smooth section. The mesh is a flat plate (a stand-in); 0.010 is the
    # smooth-laminate value this note has quoted since #455. 0.03 was the faceted
    # plate, three times the bill: even smooth, the shipped skiff pays Profile= 0.61 m2
    # of CdA at cruise, which is where the rest of its L/D is hiding (#567's bed).
    "wing":           {"drag": 0.1, "drag_forward": 0.010, "drag_side": 1.0,
                       "drag_backward": 0.010},
    "rudder":         {"drag": 0.1, "drag_forward": 0.010, "drag_side": 1.0,
                       "drag_backward": 0.010},
    "elevator":       {"drag": 0.1, "drag_forward": 0.010, "drag_side": 1.0,
                       "drag_backward": 0.010},
    "aileron":        {"drag": 0.1, "drag_forward": 0.010, "drag_side": 1.0,
                       "drag_backward": 0.010},
    # parachute: the stowed hull is small (cap drum or side pack), but the deployed
    # canopy dominates the aero pass (Cd.A in EXTRA_FIELDS.chute_area, not here), so
    # it gets its own Cd family rather than the capsule/nose-cap one.
    "chute":          {"drag": 0.9, "drag_forward": 0.6, "drag_side": 0.9,
                       "drag_backward": 1.2},
    # landing gear: a small bluff body tucked under the hull (a wheel + strut).
    "gear":           {"drag": 0.7, "drag_forward": 0.8, "drag_side": 0.9,
                       "drag_backward": 0.9},
    # landing leg: the same bluff-body family (a pad + strut + plate).
    "leg":            {"drag": 0.7, "drag_forward": 0.8, "drag_side": 0.9,
                       "drag_backward": 0.9},
    # EVA ladder: a long thin box bolted to the hull -- bluff broadside,
    # near-edge-on along its own length.
    "ladder":         {"drag": 0.7, "drag_forward": 0.8, "drag_side": 1.0,
                       "drag_backward": 0.8},
    # Solar panel (#1050): the ladder's flat box, 2 x 2 m. Broadside is a plate at rest,
    # 1.1 over its own shadow and inside the 1.35 flat-disc cap; along its own length the
    # shadow is only thickness x width, and the box is midplane-symmetric. No SUP row yet.
    "solar_panel":    {"drag": 1.0, "drag_forward": 0.2, "drag_side": 1.1,
                       "drag_backward": 0.2},
}

# Per-part Cd overrides on top of the type's family: rcs_box is a flush cube
# with no slipstream face along its own axis, so it has no low-drag side.
DRAG_CD_BY_NAME = {
    "rcs_box":        {"drag": 0.8, "drag_side": 1.1},
    # The flat-topped capsule (#1170). The cone family's 0.35 forward is what a
    # pointed shoulder buys; this part has two flat discs and a straight wall, so
    # neither end is streamlined. A cylinder is mirror-symmetric about its own
    # midplane, so forward and backward MUST agree -- an asymmetric pair here would
    # be billing a force that reversing the flow cannot produce. Blunt bodies sit
    # near 1.0 against their own silhouette, which is what the area terms use.
    "capsule_cyl_r1h2": {"drag": 1.0, "drag_forward": 1.0, "drag_side": 0.9,
                         "drag_backward": 1.0},
}

# The Cd family those tables write. It is NOT a legal EXTRA_FIELDS key: that
# table is applied before the family, so a drag key there is silently clobbered.
DRAG_KEYS = ("drag", "drag_forward", "drag_side", "drag_backward")

# #635: the same three shape anchors for the SUPERSONIC band. src/drag.h joins the
# two anchor sets across kTransonicMach..kSupersonicMach with regimeMix, on the free-
# stream Mach, once per substep. A family absent here means its cd does NOT change
# across the band -- the C++ accessors answer the subsonic anchor when there is no
# supersonic one (src/shipdef.h dragForwardSup()), never 0. That is the honest claim
# for a small strut of gear or a leg; it is not the claim for a blunt body.
#
# THE TABLE HOLDS PHYSICAL Cd, not the authored anchor, and the conversion is code, not
# arithmetic in your head. The hull bills drag_cd x the part's cd (src/vehicle.h
# drag_cd = 1.2, "--drag-cd"), which is why e.g. liftbody's drag_side 1.0 is described
# in DRAG_CD above as "1.0 x the ship's drag_cd 1.2 = 1.20, inside the measured
# 1.17-1.28". So a probe figure goes into the table as measured and comes out of the
# generator divided:
#     anchor = max(subsonic anchor, min(physical / DRAG_CD_MULT, cap / DRAG_CD_MULT))
# Getting this wrong is not academic: authoring the probe's 1.331 straight into
# drag_side_sup bills 1.597, 20% over the measurement it cites as its source, and puts
# one part's broadside on two scales -- 1.32 (measured) subsonic, 1.60 supersonic.
#
# physical comes from the Newtonian integral over the part's OWN shipped mesh
# (utils/aero_faceprobe -- built by `make aero-faceprobe` -- referenced to that mesh's
# own projected area, which is what
# partCd bills on). Read the probe's output carefully: its columns are FLOW directions,
# so its "axial(+z)" column is the game's BACKWARD (flow toward +Z puts the base upwind)
# and its "base(-z)" column is the game's FORWARD. The order below is the game's:
#   fwd / side / bwd
# Two corrections the rule applies to those columns:
#   - the cap. Newtonian gives Cp = 2 on every face normal to the flow and no lee
#     suction behind it, so a flat end reads exactly 2.000 where a real flat disc
#     measures ~1.1-1.3. Cap the PHYSICAL value at 1.35.
#   - the floor. max(subsonic, ...): a part never gets cheaper by being faster. It
#     outranks the cap, and it quietly throws the column away on a quarter of the fitted
#     axes -- nose_cap broadside measures 0.268 and still bills the authored 0.9 (its
#     subsonic anchor), engine noses measure 0.421 and bill 1.08. Both are the right
#     call: Newtonian says little about a face that is nearly parallel to the flow, and
#     a part's subsonic anchor is a fitted number, not a guess. But do not quote those
#     rows as measured. The cap does NOT reach the two families whose BASE is authored
#     blunt subsonically (capsule, nose_cap: drag_backward 1.3, so 1.56 billed at every
#     Mach) -- the floor is above it there. That predates this table and wants its own
#     argument, not a cap: #1212.
# The broadside column is the one to take at face value -- 1.17-1.33 across every fat
# body, exactly the blunt-shoulder case Newtonian is good at. The axial column is the
# one that needs the cap.
# What the table is FOR: a shallow nose cap is authored 0.35 nose-first, a genuine
# subsonic figure, and the same mesh measures 1.597 nose-on. That is the wall a
# spaceplane pushes through; nothing here moves a subsonic hull at all (regimeMix is
# 0 below Mach 0.75).
DRAG_CD_MULT = 1.2        # src/vehicle.h Vehicle::drag_cd (cli.h --drag-cd) -- the bill
                        # multiplier. Not pinned to the C++ default from here; the C++
                        # side states the same 1.2 in test_aerosweep's catalogue pin.
DRAG_SUP_PHYS_CAP = 1.35  # a real flat disc, not Newtonian's 2.000

DRAG_CD_SUP = {
    # The 2 m pod (family yardstick; capsule_r0.5h1.5 measures 0.234/1.253/2.000 --
    # a pointed end stays pointed either way, so the family number is not a big lie).
    "capsule":        (0.354, 1.168, 2.000),
    # blunt cylinder both ends
    "fuel_tank":      (2.000, 1.331, 2.000),
    "jet_tank":       (2.000, 1.331, 2.000),
    "cargo":          (2.000, 1.331, 2.000),
    # engine bells: measured on `engine`'s mesh; orbital/nuclear reuse it
    "engine":         (0.421, 1.213, 2.000),
    "orbital_engine": (0.421, 1.213, 2.000),
    "nuclear_engine": (0.421, 1.213, 2.000),
    "adapter":        (1.228, 0.924, 2.000),
    # Measured over meshes/jet.obj, the nacelle that replaced the bell (#1621): 0.933
    # exhaust-on, 1.268 broadside, 1.864 mouth-on. Slots kept as the bell's row had them --
    # whether the family has fwd/bwd transposed is #1622, not an art commit's call.
    "jet":            (0.933, 1.268, 1.864),
    # Measured over meshes/propeller.obj, not the nacelle it used to borrow: 1.535 along
    # the shaft, 1.387 broadside to the blade faces, 1.680 back. All three clear the cap,
    # so the row bills 1.125 on every axis; the axes it cannot split is #1618.
    "propeller":      (1.535, 1.387, 1.680),
    # The pucks (wheel / battery / rtg / mono tank / decoupler / dock port / pod).
    # barometer, thermometer and rcs_box stay out: they are a 0.05 m stick and a small
    # cube, and the puck's measurement says nothing about either.
    "reaction_wheel": (2.000, 1.331, 2.000),
    "materials_pod":  (2.000, 1.331, 2.000),
    "battery":        (2.000, 1.331, 2.000),
    "rtg":            (2.000, 1.331, 2.000),
    "mono_tank":      (2.000, 1.331, 2.000),
    "decoupler":      (2.000, 1.331, 2.000),
    "docking_port":   (2.000, 1.331, 2.000),
    # a shallow cone (0.5 m on a 2 m base) is nearly a flat disc apex-first; its
    # broadside measures 0.268, so the subsonic 0.9 floors that axis (Newtonian is not
    # reliable on a slender side, and the floor is what keeps the pair honest)
    "nose_cap":       (1.597, 0.268, 2.000),
    "kerbal":         (0.998, 1.171, 0.998),
    # liftbody is ABSENT on purpose. #1107 solved this hull's glide as a PAIR -- body_lift
    # 0.65 against drag_side 1.0 / drag_forward 0.1, best glide body_lift / (2 sqrt(cdSide
    # x cdForward)) = 1.03 -- and body_lift has NO regime law (drag.h #1097). Raising only
    # the cd across the band collapses that closed form to 0.59, so it bends a fitted
    # flight path with nothing bending the lift beside it. Author both numbers or neither.
    # Left out: chute (its own CdA term dominates), gear, leg, ladder (small area), the
    # small rcs puck, and every LIFTING/STEERING surface (wing, rudder, elevator, aileron),
    # whose regime cd is its thickness-to-chord through drag.h::waveCd. The loader refuses
    # these keys on a part with lift_area or control_area, so a typo here fails at startup.
}

# A part whose shape is not its type's (the flat-topped capsule has two flat discs,
# not a pointed shoulder).
DRAG_CD_SUP_BY_NAME = {
    "capsule_cyl_r1h2": (2.000, 1.331, 2.000),
    "jet_r0.25h1":      (0.883, 1.302, 1.849),
    # Measured over the shipped cone meshes with utils/aero_faceprobe on 2026-11-26
    # (it sat in tmp/n1099/ then -- #1214 moved it under version control).
    # The axial column is Newtonian's `2 sin^2(theta)` on the base disc to three
    # digits -- h/r 2 -> 0.400, h/r 3 -> 0.200 -- which is the whole reason these
    # parts exist: the three shipped nose caps are all h/r 0.50 and read 1.597, a
    # wall with a dimple in it (#1211). The base is Newtonian's bare 2.000, which the
    # cap pulls back to 1.35. The broadside column is honest for r1h3 (1.199 ships)
    # and thrown away for r1h2: the subsonic side anchor 0.9 is the floor, so it bills
    # 1.08 instead of the measured 1.067 -- #1212's max() rule in miniature.
    "nose_cone_r1h2":   (0.397, 1.067, 2.000),
    "nose_cone_r1h3":   (0.198, 1.199, 2.000),
}

DRAG_SUP_KEYS = ("drag_forward_sup", "drag_side_sup", "drag_backward_sup")

# --- the body_lift ledger (#1141, #1383; roadmap R1's exit criterion) ---------
# A hull part lifts only if it opts in with `body_lift`, and 73 of the 75 hull defs do
# not. Silence and refusal look identical in parts.json, so the refusal lives here, one
# row per family, naming the ticket that owes the number. The criterion is "every hull
# def either authors body_lift or names the refusing ticket"; check_body_lift_ledger()
# is what makes that a fact rather than a count someone re-derives by hand.
#
# The reasons are measurements, not tastes. utils/aero_faceprobe (findings/06 in the
# 2026-12-02 aero roadmap) integrates the signed low-alpha lift slope over each shipped
# mesh in the kernel's own units; 64 of 74 hull defs come out NEGATIVE, and the sign
# tracks the front face. A blunt cap's tilt is what that integral measures, and the
# union already bills the same face as drag_forward -- so there is no derived value to
# take until #1383 supplies a subsonic fineness-ratio law.
#
# Every figure below is a row of that survey's per-type table, re-derivable with
#   python3 reports/aerodynamics-roadmap2026_12_02/findings/survey_lift_slope.py
# "ceiling" is the pair rule of finding 05 -- 1.05 x 2 sqrt(cdSide x cdForward), pinned in
# C++ by test_the_lifting_body_pair_is_fitted -- i.e. how much body_lift the part MAY carry.
BODY_LIFT_REFUSAL = {
    # Round cylinders, last in R1's order and with the smallest values when they come:
    # a bare circular cylinder has almost no circulation lift, and what lifts in a
    # stacked row is the stack's chines, already billed per part by #945's silhouette
    # credit. The measured slope is the cap, not the cylinder.
    "fuel_tank":      "#1383 (no subsonic law); -1.865..-0.983/rad is a blunt cap the union already bills as drag_forward; #945 bills the stack's chines; ceiling 2.202",
    "jet_tank":       "#1383; as fuel_tank: -1.729..-0.983/rad, ceiling 2.202",
    "mono_tank":      "#1383; -1.915/rad (puck), ceiling 2.089",
    "battery":        "#1383; -1.915/rad (puck). Its ceiling of 2.089 is the shape of the rule made visible: the blunter the part, the more lift the gate lets it claim",
    "reaction_wheel": "#1383; -1.915/rad (puck), ceiling 2.089",
    "rtg":            "#1383; -1.915/rad (puck), ceiling 2.089",
    "materials_pod":  "#1383; -1.915/rad (puck), ceiling 2.089",
    "docking_port":   "#1383; -1.915/rad (puck), ceiling 2.089",
    "decoupler":      "#1383; -1.915/rad (the barrels) to -0.354 (the radial disc), ceiling 2.089",
    "rcs":            "#1383; -1.525/rad, and the 2.310 ceiling is the proof the pair rule prices allowance rather than lift: a 0.3 m cube may claim 2.2 of body_lift and the gate is untroubled",
    "cargo":          "#1383; -1.508/rad (blunt box), ceiling 2.202",
    # Engines and the nacelle. The nacelle's ends are measured (drag_forward_sup 0.778), so
    # this family is not short of geometry -- it is short of a SUBSONIC law, and the jet
    # owes its intake momentum defect to #1207 before any hull-lift number.
    "engine":         "#1383; -1.982/rad, ceiling 1.992",
    "orbital_engine": "#1383; -1.982/rad (reuses the engine mesh), ceiling 1.992",
    "nuclear_engine": "#1383; -1.982/rad (reuses the engine mesh), ceiling 1.992",
    "jet":            "#1383, and #1207 first: a nacelle's intake momentum defect is not in the aero bill at all; -1.627 (2 m) to -1.451 (0.5 m) measured over the nacelle's own mesh, it read -1.982 while the family wore engine.obj; ceiling 0.813",
    "propeller":      "#1383; -0.599/rad measured over the disc's own mesh (it read -1.982 while the family wore engine.obj), ceiling 0.813 -- and the disc's push is momentum billed by drag.h propeller(), never hull lift",
    "adapter":        "#1383; -1.982/rad (flat-ended) to -0.458 (conical), ceiling 1.992",
    "nose_cap":       "#1383; -1.185/rad -- h/r 0.50, a wall with a dimple (#1211); ceiling 1.179",
    # THE ONES THAT WOULD OPT IN NEXT. These are the only hull families whose own mesh
    # argues they lift: +1.184..+1.576/rad for the nose cones, +1.268..+1.505 for the
    # pods. The number still comes from #1383, not from the mesh, because the pair
    # ceiling sits BELOW the measured slope. This is R1 step 4's corrected order:
    # noses, not boxes.
    "nose_cone":      "#1383 -- but first to opt in when it lands: +1.184..+1.576/rad measured, capped by the pair at 0.772",
    "capsule":        "#1383 -- second in line: the pods measure +1.268..+1.505/rad against a 1.111 ceiling, while capsule_cyl_r1h2 (flat-topped, +Z both ends) measures -1.508 against 1.992",
    "gear":           "#1383; +1.712/rad is real deflection, but #1305 governs what a stowed leg presents and a strut is not worth a drag re-fit; ceiling 1.782",
    "leg":            "#1383; +0.680/rad, as gear; ceiling 1.782",
    "kerbal":         "#1383; +0.186/rad -- a passenger, not a lifting surface; ceiling 1.409",
    "barometer":      "#1141: a 0.05 m stick, -0.354/rad; the same reason it is absent from DRAG_CD_SUP",
    "thermometer":    "#1141: a 0.05 m stick, -0.354/rad",
    "ladder":         "#1383; -1.425/rad (0.5 m) to -0.354 (2 m), and EVA furniture no one stacks for lift; ceiling 1.878",
    # A panel's broadside is a brake, not a wing: 6 cm thick, mounted off-axis on a hull
    # that would roll from any lift it did make, and it wants to face the sky, not the flow.
    "solar_panel":    "#1050; bluff flat box, no lifting surface claimed",
    "chute":          "#559: a deployed chute bills its own chute_area CdA, not hull lift; -1.185/rad measured on the old nose-cap cap (inherited)",
    "fuel_link":      "virtual: no mesh, so the silhouette law has nothing to project",
}

# --- the catalog: (name, type, mesh, texture). Add a part = add a line. ----
# fuel_link is virtual (mesh/texture = None). Radial sizes 1.0 / 1.5 / 2.25 m.
PARTS = [
    ("capsule",          "capsule",        "meshes/capsule.obj",                  "textures/capsule.png"),
    # The light pod a small aeroplane is built around. At r1 every family member
    # puts 3.1 m2 of disc in the flow and >1 t on the airframe, which caps the
    # whole game's L/D near 2 no matter how much wing you add (#490).
    ("capsule_r0.5h1.5", "capsule",        "meshes/capsule_r0.5h1.5.obj",         "textures/capsule.png"),
    ("capsule_r1.5h3",   "capsule",        "meshes/capsule_r1.5h3.obj",           "textures/capsule.png"),
    ("capsule_r2.25h4.5","capsule",        "meshes/capsule_r2.25h4.5.obj",        "textures/capsule.png"),
    # The flat-topped pod (#1170). Every other capsule is a truncated cone whose top
    # radius is a quarter of its base, so a 2 m docking port (docking_port_r1, radius
    # 1.0) bolted on top sits on a slope with 0.75 m of ring overhanging the
    # shoulder. Same radius and height as `capsule`, straight wall: the port's radius
    # IS the capsule's, so it lands flush and its bore stays on the stack axis.
    # Its own texture, not the cone's: gen_part_textures.py bakes each canvas
    # against that shape's own UV layout, and the tube's wall is a different
    # set of patches entirely.
    ("capsule_cyl_r1h2", "capsule",        "meshes/capsule_cyl_r1h2.obj",         "textures/capsule_cyl.png"),
    ("reaction_wheel",   "reaction_wheel", "meshes/reaction_wheel_r1h0.25.obj",   "textures/reaction_wheel.png"),
    ("reaction_wheel_r1.5h0.375",  "reaction_wheel", "meshes/reaction_wheel_r1.5h0.375.obj",  "textures/reaction_wheel.png"),
    ("reaction_wheel_r2.25h0.5625","reaction_wheel", "meshes/reaction_wheel_r2.25h0.5625.obj","textures/reaction_wheel.png"),
    ("battery",          "battery",        "meshes/reaction_wheel_r1h0.25.obj",   "textures/battery.png"),
    ("battery_r1.5h0.375","battery",       "meshes/reaction_wheel_r1.5h0.375.obj","textures/battery.png"),
    ("battery_r2.25h0.5625","battery",     "meshes/reaction_wheel_r2.25h0.5625.obj","textures/battery.png"),
    ("rtg",              "rtg",            "meshes/reaction_wheel_r1h0.25.obj",   "textures/rtg.png"),
    ("rtg_r1.5h0.375",   "rtg",            "meshes/reaction_wheel_r1.5h0.375.obj","textures/rtg.png"),
    ("rtg_r2.25h0.5625", "rtg",            "meshes/reaction_wheel_r2.25h0.5625.obj","textures/rtg.png"),
    ("engine",           "engine",         "meshes/engine.obj",                   "textures/engine.png"),
    ("engine_r1.5h3",    "engine",         "meshes/engine_r1.5h3.obj",            "textures/engine.png"),
    ("engine_r2.25h4.5", "engine",         "meshes/engine_r2.25h4.5.obj",         "textures/engine.png"),
    ("orbital_engine",        "orbital_engine", "meshes/orbital_engine.obj",              "textures/engine.png"),
    ("orbital_engine_r1.5h1.5","orbital_engine", "meshes/orbital_engine_r1.5h1.5.obj",     "textures/engine.png"),
    ("orbital_engine_r2.25h2.25","orbital_engine","meshes/orbital_engine_r2.25h2.25.obj", "textures/engine.png"),
    ("nuclear_engine",   "nuclear_engine", "meshes/nuclear_engine.obj",             "textures/engine.png"),
    # The nacelle (#1621), not the bell it used to wear: a cowl with its mouth at +Z --
    # the direction it pushes -- and a centrebody. The box is not a free knob: radius and
    # height off this mesh mint the mass, jet_intake_area, jet_fan_thrust and the pump.
    ("jet",            "jet",            "meshes/jet.obj",                      "textures/jet_engine.png"),
    # A jet small enough for a light aeroplane: 6.0 kN on a 43.75 kg engine, which is
    # 137 N/kg -- enough to get 200 kg of airframe flying (#490).
    # The two nacelle sizes pack different atlases, so each gets its own baked canvas.
    ("jet_r0.25h1",    "jet",            "meshes/jet_r0.25h1.obj",              "textures/jet_engine_small.png"),
    # For the skies a jet cannot breathe (#1605): a 2 m disc on 150 kW, paid in watts.
    # The disc is its own mesh now, from gen_propeller.py: a spinner under two blades,
    # tip-to-tip along X, since radius is the mesh's widest half-span and prop_area's disc.
    ("prop_r1",        "propeller",      "meshes/propeller.obj",                "textures/propeller.png"),
    ("jet_tank_r0.4h2",  "jet_tank",     "meshes/tank_r0.4h2.obj",              "textures/fuel_tank.png"),
    ("jet_tank_r1h1",  "jet_tank",       "meshes/tank_r1h1.obj",                "textures/fuel_tank.png"),
    ("jet_tank_r1h3",  "jet_tank",       "meshes/tank_r1h3.obj",                "textures/fuel_tank.png"),
    ("jet_tank_r1h5",  "jet_tank",       "meshes/tank_r1h5.obj",                "textures/fuel_tank.png"),
    ("fuel_tank",        "fuel_tank",      "meshes/fuel_tank.obj",                "textures/fuel_tank.png"),
    ("tank_r1h1",        "fuel_tank",      "meshes/tank_r1h1.obj",                "textures/fuel_tank.png"),
    ("tank_r1h3",        "fuel_tank",      "meshes/tank_r1h3.obj",                "textures/fuel_tank.png"),
    ("tank_r1h5",        "fuel_tank",      "meshes/tank_r1h5.obj",                "textures/fuel_tank.png"),
    ("tank_r1.5h1",      "fuel_tank",      "meshes/tank_r1.5h1.obj",              "textures/fuel_tank.png"),
    ("tank_r1.5h2",      "fuel_tank",      "meshes/tank_r1.5h2.obj",              "textures/fuel_tank.png"),
    ("tank_r1.5h3",      "fuel_tank",      "meshes/tank_r1.5h3.obj",              "textures/fuel_tank.png"),
    ("tank_r1.5h5",      "fuel_tank",      "meshes/tank_r1.5h5.obj",              "textures/fuel_tank.png"),
    ("tank_r2.25h1",     "fuel_tank",      "meshes/tank_r2.25h1.obj",             "textures/fuel_tank.png"),
    ("tank_r2.25h3",     "fuel_tank",      "meshes/tank_r2.25h3.obj",             "textures/fuel_tank.png"),
    ("tank_r2.25h5",     "fuel_tank",      "meshes/tank_r2.25h5.obj",             "textures/fuel_tank.png"),
    ("mono_tank_r1",     "mono_tank",      "meshes/reaction_wheel_r1h0.25.obj",   "textures/mono_tank.png"),
    ("mono_tank_r1.5",   "mono_tank",      "meshes/reaction_wheel_r1.5h0.375.obj","textures/mono_tank.png"),
    ("mono_tank_r2.25",  "mono_tank",      "meshes/reaction_wheel_r2.25h0.5625.obj","textures/mono_tank.png"),
    # rcs_box is the only RCS hardware: a surface-mounted cube with authored
    # bells, so it cannot claim a face its mount occupies (#1120).
    ("rcs_box",          "rcs",            "meshes/rcs_box.obj",                  "textures/rcs_box.png"),
    ("adapter_r1to1.5",  "adapter",        "meshes/adapter_r1to1.5.obj",          "textures/adapter.png"),
    ("adapter_r1to2.25", "adapter",        "meshes/adapter_r1to2.25.obj",         "textures/adapter.png"),
    ("adapter_r1.5to1",  "adapter",        "meshes/adapter_r1.5to1.obj",          "textures/adapter.png"),
    ("adapter_r1.5to2.25","adapter",       "meshes/adapter_r1.5to2.25.obj",       "textures/adapter.png"),
    ("adapter_r2.25to1", "adapter",        "meshes/adapter_r2.25to1.obj",         "textures/adapter.png"),
    ("adapter_r2.25to1.5","adapter",       "meshes/adapter_r2.25to1.5.obj",       "textures/adapter.png"),
    ("decoupler_r1",     "decoupler",      "meshes/decoupler_r1.obj",             "textures/decoupler.png"),
    ("decoupler_r1.5",   "decoupler",      "meshes/decoupler_r1.5.obj",           "textures/decoupler.png"),
    ("decoupler_r2.25",  "decoupler",      "meshes/decoupler_r2.25.obj",          "textures/decoupler.png"),
    # Its own canvas: the radial disc maps each face across the whole 0..1 square
    # and cannot sample the barrel decoupler's island layout (#1774).
    ("decoupler_radial", "decoupler",      "meshes/decoupler_radial.obj",         "textures/decoupler_radial.png"),
    ("docking_port_r1",    "docking_port", "meshes/docking_port_r1.obj",          "textures/docking_port.png"),
    ("docking_port_r1.5",  "docking_port", "meshes/docking_port_r1.5.obj",        "textures/docking_port.png"),
    ("docking_port_r2.25", "docking_port", "meshes/docking_port_r2.25.obj",       "textures/docking_port.png"),
    ("nose_cap",         "nose_cap",       "meshes/nose_cap.obj",                 "textures/nose_cap.png"),
    ("nose_cap_r1.5h0.75","nose_cap",      "meshes/nose_cap_r1.5h0.75.obj",       "textures/nose_cap.png"),
    ("nose_cap_r2.25h1.125","nose_cap",    "meshes/nose_cap_r2.25h1.125.obj",     "textures/nose_cap.png"),
    # The slender nose (#1211), lathed from a straight profile: h/r 2 and 3 instead of
    # the caps' 0.50. Its base radius EQUALS the radius of the stack it closes, the way
    # `adapter_*` does, because the hull bills the union of the silhouettes at the cd of
    # whatever sits upwind: on an r1 spine an r1.5 cone in front measured unionA 7.02
    # against 3.12 for the same hull cd 0.230, so a cone wider than the body is a
    # balloon, and a narrower one leaves a blunt shoulder that still votes.
    # Two candidates, two atlases: gen_lathe packs the two cone sizes differently, so
    # each needs a canvas baked against its own layout (#1774).
    ("nose_cone_r1h2", "nose_cone",      "meshes/nose_cone_r1h2.obj",             "textures/nose_cone_r1h2.png"),
    ("nose_cone_r1h3", "nose_cone",      "meshes/nose_cone_r1h3.obj",             "textures/nose_cone.png"),
    ("kerbal",           "kerbal",         "meshes/kerbal.obj",                   "textures/kerbal.png"),
    ("cargo",            "cargo",          "meshes/fuel_tank.obj",                "textures/fuel_tank.png"),
    ("materials_pod",    "materials_pod",  "meshes/materials_pod.obj",           "textures/materials_pod.png"),
    ("barometer",        "barometer",      "meshes/barometer.obj",                "textures/barometer.png"),
    # #667: the other end of the air. Same stick, same art -- an instrument's
    # identity is its family + what it measures, not its mesh.
    ("thermometer",      "thermometer",    "meshes/barometer.obj",                "textures/barometer.png"),
    ("wing",             "wing",           "meshes/wing_r2h2.obj",                "textures/wing.png"),
    # High-aspect-ratio surfaces. inducedCd charges a part at ITS OWN span/area,
    # so the `wing` default (4 m2 of planform on a 4 m mesh span) pays that AR no
    # matter how a pair of them is arranged; these give an airframe a span worth
    # inducing.
    ("wing_r3h1.8",      "wing",           "meshes/wing_r3h1.8.obj",              "textures/wing.png"),
    # The span a 5-600 kg airframe wants. inducedCd charges (cl*A)^2 / (pi*e*span^2),
    # so span^2 is the only shape term and span is how lift gets bought cheap. Chord
    # buys lift too -- less AoA, a lower stall floor -- but pays profile drag and mass,
    # and moves the bill only by changing the speed and trim the hull settles at
    # (measured, #567: 12 m -> 16 m took the skiff from 0.488 to 0.333 m2 of Induced=
    # and its glide from L/D 7.5 to 8.6, while chord at a fixed span moved the bill UP,
    # 0.276 -> 0.333 at 16 m). The 1.5 m chord also stops the wing being a third of the
    # body again.
    ("wing_r4h1.5",      "wing",           "meshes/wing_r4h1.5.obj",              "textures/wing.png"),
    ("wing_r1h1",        "wing",           "meshes/wing_r1h1.obj",                "textures/wing.png"),
    ("wing_r0.7h1",      "wing",           "meshes/wing_r0.7h1.obj",              "textures/wing.png"),
    # Control surfaces share the fin mesh and UV atlas but get their own accent
    # colour per axis (#1776): aileron green, elevator red, rudder blue.
    ("rudder",           "rudder",         "meshes/fin_r1h2.obj",                 "textures/rudder.png"),
    ("rudder_r0.6h0.8",  "rudder",         "meshes/fin_r0.6h0.8.obj",             "textures/rudder.png"),
    ("elevator",         "elevator",       "meshes/fin_r1h2.obj",                 "textures/elevator.png"),
    ("elevator_r0.8h0.7","elevator",       "meshes/fin_r0.8h0.7.obj",             "textures/elevator.png"),
    ("aileron",          "aileron",        "meshes/fin_r1h2.obj",                 "textures/aileron.png"),
    ("aileron_r0.8h0.7", "aileron",        "meshes/fin_r0.8h0.7.obj",            "textures/aileron.png"),
    # the parachutes (#1776): the stacked cap seats on the conic capsule's 0.5 m top,
    # the radial pack bolts to a hull side. Both draw the shared canopy overlay.
    ("chute",            "chute",          "meshes/chute_cap.obj",                "textures/chute_cap.png"),
    ("chute_radial",     "chute",          "meshes/chute_radial.obj",             "textures/chute_radial.png"),
    # landing gear (utils/art/gen_gear.py): a wheel on a strut, surface-mounted under
    # the hull. The ground law (src/wheel.h) rolls it; one size for v1. gear_nose
    # is the same wheel with steering (the nose wheel); the mains stay fixed.
    ("gear",             "gear",           "meshes/gear.obj",                     "textures/gear.png"),
    ("gear_nose",        "gear",           "meshes/gear.obj",                     "textures/gear.png"),
    # rocket landing leg (utils/art/gen_leg.py): a footpad on a splayed strut with
    # a mount plate at the top, surface-mounted on a tank's side. The ground
    # law (src/wheel.h via the leg loop) stands it; one size for v1, sized for
    # the 2 m engine class (reports/landing-legs2026_11_21).
    ("leg",              "leg",            "meshes/leg.obj",                      "textures/leg.png"),
    # EVA ladder (utils/art/gen_ladder.py): a long box surface-mounted on the hull's
    # side; the kerbal climbs the segment its "ladder" field authors. Three
    # sizes (#1078): 2 m, 1 m and 0.5 m -- all one art family, the length is
    # the size. (0.25 m waits on a pass over the EVA transfer bands, #1093.)
    ("ladder",           "ladder",         "meshes/ladder.obj",                   "textures/ladder.png"),
    ("ladder_1m",        "ladder",         "meshes/ladder_1m.obj",                "textures/ladder.png"),
    ("ladder_0.5m",      "ladder",         "meshes/ladder_0.5m.obj",              "textures/ladder.png"),
    # Solar panel (#1050): the ladder's flat-box family (gen_ladder.py) turned 2 x 2 m and
    # 6 cm thin, surface-mounted with its face -- the part's +X -- off the hull. It authors
    # an aperture; the watts follow from the sky, so they are the sim's (src/vehicle.cpp).
    ("solar_panel",      "solar_panel",    "meshes/solar_panel.obj",              "textures/solar_panel.png"),
    ("fuel_link",        "fuel_link",      None,                           None),
    # The hull family that opts in to body lift (#1097), flown by flight/1097-a. A
    # chined lifting-body SECTION -- flat bottom, chined shoulders, ends alike --
    # generated by utils/art/gen_hull.py (#1231 redrew it: it used to be a 4 x 0.5 x
    # 1.6 m plate, which is a test fixture wearing a hull's name). Every older family
    # stays at body_lift 0 until the drag-anchor re-fit (their drag_side already prices
    # a crossflow share). The family is named by SPAN, not by r/h: span is what a
    # lifting body is quoted by, and the two sections are one profile at 1:0.5.
    ("liftbody_4m",      "liftbody",       "meshes/liftbody_4m.obj",              "textures/liftbody.png"),
    ("liftbody_2m",      "liftbody",       "meshes/liftbody_2m.obj",              "textures/liftbody.png"),
]

# per-part extra fields that do NOT derive from the geometry (crew, declared
# masses, shrouds, flags). decoupler_r2.25/docking_port_r2.25 declare height
# because mesh_geom rounds 0.5625 to 0.562.
EXTRA_FIELDS = {
    "engine":                {"shroud": "meshes/engine_shroud.obj",
                              "shroud_texture": "textures/engine_shroud.png"},
    "engine_r1.5h3":         {"shroud": "meshes/engine_r1.5h3_shroud.obj",
                              "shroud_texture": "textures/engine_shroud.png"},
    "engine_r2.25h4.5":      {"shroud": "meshes/engine_r2.25h4.5_shroud.obj",
                              "shroud_texture": "textures/engine_shroud.png"},
    "orbital_engine":        {"shroud": "meshes/orbital_engine_shroud.obj",
                              "shroud_texture": "textures/engine_shroud.png"},
    "orbital_engine_r1.5h1.5":  {"shroud": "meshes/orbital_engine_r1.5h1.5_shroud.obj",
                                 "shroud_texture": "textures/engine_shroud.png"},
    "orbital_engine_r2.25h2.25":  {"shroud": "meshes/orbital_engine_r2.25h2.25_shroud.obj",
                                   "shroud_texture": "textures/engine_shroud.png"},
    "nuclear_engine":            {"shroud": "meshes/nuclear_engine_shroud.obj",
                                  "shroud_texture": "textures/engine_shroud.png"},
    # No shroud for the nacelle. A shroud fairings an open bell when a part hangs off its
    # exhaust face; the duct is already a closed cowl, so wrapping it just doubles the
    # silhouette. These rows existed only because the family wore the engine's mesh.
    "capsule":           {"crew_capacity": 1, "experiment_storage": "container"},
    "capsule_r0.5h1.5":  {"crew_capacity": 1, "experiment_storage": "container"},
    "capsule_r1.5h3":    {"crew_capacity": 3, "experiment_storage": "container"},
    "capsule_r2.25h4.5": {"crew_capacity": 6, "experiment_storage": "container"},
    # 2 crew, not the cone's 1: the straight wall is what buys it. The cabin a
    # kerbal actually fits in is 6.24 m3 against the cone r1h2's 2.73, and the
    # family's own ladder (1m:1, 2m cone:1, 3m:3, 4.5m:6) puts that volume between
    # the 2 m cone and the 3 m one. Life support and the built-in battery ride this
    # number (CAPSULE_LIFE_SUPPORT_W_PER_CREW / _BATTERY_WH_PER_CREW), so the pod
    # that carries two also drains for two.
    "capsule_cyl_r1h2": {"crew_capacity": 2, "experiment_storage": "container"},
    # kerbal: DRY mass (full-EVA-gear minus the 10 kg RCS hydrazine, a separate
    # capacity). Suit inventory pocket; science courier (1 finding per family).
    "kerbal":            {"mass": 87.05, "capacity": {"hydrazine": 10.0},
                          "inventory_capacity": 3, "experiment_storage": "courier"},
    "cargo":             {"inventory_capacity": 10},
    # #1097: the signed body-lift anchor (drag.h::bodyLiftCdA), fitted AGAINST the
    # drag anchors by #1107 rather than on its own: over cdSide 1.0 / cdForward 0.1
    # the pair's best glide is body_lift / (2 sqrt(cdSide x cdForward)), so 0.65
    # buys 1.03 -- a flat plate's ~1:1 ceiling. The first pass at 0.9 bought 1.36,
    # which is a plate gliding better than a plate. tests/test_aerosweep.cpp pins it.
    # The SAME cl on both sections: body_lift is dimensionless and the law multiplies
    # it by the part's own visible silhouette, so the 2 m hull lifts a quarter of what
    # the 4 m one does with no second number to keep honest.
    "liftbody_4m":       {"body_lift": 0.65},
    "liftbody_2m":       {"body_lift": 0.65},
    "materials_pod":     {"experiment_family": "materials study",
                          "experiment_storage": "instrument"},
    # rcs_box: a flush 0.3 m cube of five fixed bells, surface-mounted. Mass and
    # the per-nozzle rating are DECLARED (like the decouplers'), and the bells
    # are authored -- the -X mount face has none, so it cannot fire into the
    # hull (src/rcs.h, #428). It is the catalog's ONLY RCS hardware: a part whose
    # rating scaled with its size implied bells on faces its mounts occupy
    # (#1120 deleted rcs_r1/.5/2.25, which did exactly that as inline stack parts).
    "rcs_box":           {"mass": 12.0, "rcs_thrust": 60,
                          "rcs_nozzle_dirs": [
                              [1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]},
    # barometer: tiny stick instrument, mass declared (mesh supplies shape only);
    # scores biome-specific science only on the surface (res/data/experiments.json).
    "barometer":         {"mass": 10, "experiment_family": "barometer",
                          "experiment_storage": "instrument"},
    # thermometer: the same stick measuring the other half of the air (#667).
    "thermometer":       {"mass": 10, "experiment_family": "thermometer",
                          "experiment_storage": "instrument"},
    "decoupler_r1":      {"mass": 50, "decoupler": True, "fuel_barrier": True},
    "decoupler_r1.5":    {"mass": 75, "decoupler": True, "fuel_barrier": True},
    "decoupler_r2.25":   {"mass": 110, "decoupler": True, "fuel_barrier": True,
                          "height": 0.5625},
    "decoupler_radial":  {"mass": 40, "decoupler": True, "fuel_barrier": True},
    "docking_port_r1":   {"mass": 50, "docking_port": True, "fuel_barrier": True},
    "docking_port_r1.5": {"mass": 75, "docking_port": True, "fuel_barrier": True},
    "docking_port_r2.25":{"mass": 110, "docking_port": True, "fuel_barrier": True,
                         "height": 0.5625},
    # chutes (#1776): masses and canopy areas are DECLARED (like the decouplers and
    # the barometer) because a stowed canopy's mass is not hull volume; chute_area is
    # the deployed Cd.A (m^2, src/drag.h) and the canopy art is an overlay.
    "chute":             {"mass": 150.0, "chute_area": 25.0,
                          "chute_mesh": "meshes/chute_canopy.obj",
                          "chute_texture": "textures/chute.png"},
    # the radial pack: a side-mounted box, surface-only node on its -X hull face.
    "chute_radial":      {"mass": 50.0, "chute_area": 10.0,
                          "chute_mesh": "meshes/chute_canopy.obj",
                          "chute_texture": "textures/chute.png",
                          "nodes": [{"id": "srf", "pos": [-0.06, 0.0, 0.0],
                                     "dir": [-1.0, 0.0, 0.0], "surface": True}]},
    # gear: mass + suspension declared (one size for v1). wheel_radius is derived
    # from the mesh in generate(). The surface node is the strut top (+Z), so the
    # wheel hangs below the belly it is bolted to; the rolling direction is the
    # part's +Y (src/wheel.h).
    #
    # LANDING STROKE (#1158, #1254, wheel.h "RIDE HEIGHT"): the contact face rides
    # (travel - compression) above the ray hit, so the stroke left for a touchdown
    # is travel - comp. #1158 cut travel 0.4 -> 0.15 to shrink the visible float
    # back when float and stroke were ONE quantity. #1166 (landed) telescopes the
    # drawn mesh by the spare stroke (wheel_float below), so the rubber now sits
    # 0.02 m off the deck whatever the travel -- the look-fix no longer needs a
    # short strut, and the short strut was costing the landing.
    # What 0.15 cost: the nose wheel is the worst corner (it parks ~0.11 m in,
    # #1218), leaving ~0.04 m of stroke ~= 1 m/s of sink. A 1-3 m/s touchdown
    # bottomed it out, the drawn wheel penetrated the deck, and the crosswind-yawed
    # wheel's tangential grab (13 kN, 1.5 m below the COM) pitched the hull over
    # the nose -- the "bicycle over the bars" endo of #1254. Restoring 0.4 gives
    # the nose ~0.29 m of cushion; measured gentle landings (skiff T-2500,
    # spaceplane T-1500/2500) stand upright with the nose clear (gap +0.05) where
    # 0.15 endoed (pitch -78 / -63 / -83 deg). e2e 1254-lands-gentle pins it.
    # The spring/damp pair is unchanged (25000 / 3000, heave zeta ~0.64): stroke,
    # not rate, is what the endo needed. Heavy hulls still rate themselves to the
    # load (src/wheel.h::sizingFactor at kRideStroke = 0.106 m), so the 4.1 t
    # spaceplane stands on 125 kN/m; light hulls pass through the rule untouched.
    # 1158-b pins the collision clearance (gap, ~0.29..0.33 at 0.4) and the drawn
    # float (drawgap, 0.02) separately -- the two quantities #1166 un-welded.
    "gear":              {"mass": 30.0, "wheel_travel": 0.4, "wheel_spring": 25000.0,
                          "wheel_damp": 3000.0, "wheel_steer": 0.0,
                          # wheel_float: the DRAWN clearance (#1166). The mesh slides down
                          # its strut axis by the spare stroke (src/wheel.h::visualSlide),
                          # so the visible float is this number rather than travel-comp.
                          # 0.02 reads as rubber on the deck without a visible gap.
                          "wheel_float": 0.02,
                          # sleeve: the exposed rod (#1302). The drawn gear mesh slides down
                          # its strut axis by the spare stroke, and its authored top IS the
                          # mount face, so the slide opens that much air between the hull and
                          # the strut. Vehicle::Draw hangs this unit post from the mount face
                          # down to the mesh top, which keeps the strut bolted to the hull.
                          "sleeve": "meshes/gear_sleeve.obj",
                          "sleeve_texture": "textures/gear_sleeve.png",
                          "nodes": [{"id": "srf", "pos": [0.0, 0.0, 0.65],
                                     "dir": [0.0, 0.0, 1.0], "surface": True}]},
    "fuel_link":         {"fuel_link": True},
}

# The nose wheel is the same gear with steering authority (deg); the mains are
# fixed. Same mesh, same suspension -- only wheel_steer differs.
EXTRA_FIELDS["gear_nose"] = dict(EXTRA_FIELDS["gear"], wheel_steer=20.0)

# leg: mass + suspension declared (one size for v1). leg_foot is the distance
# from the part origin (footpad centre) to the pad contact face along -Z --
# the wheel_radius analogue for the leg ground loop. The surface node is the
# plate's hull-side face; keep in sync with gen_leg.py's defaults (drop 2.6,
# splay 20 deg, plate-thick 0.08): node x = -(2.6*tan(20) + 0.04) = -0.986.
# travel is the float AND the landing stroke -- see the gear note above
# (#1158). 0.4 -> 0.15 puts the racer_legs footpads 0.024..0.038 m off the
# ground instead of 0.273..0.302 m, at a rest compression of 0.112..0.126 of the
# stroke. The ceiling that trades away: 4 legs at k=60000 hold 36 kN, which an
# even share says is 3.7 t -- but the measured share is uneven (0.112..0.126
# across the four), so the FIRST leg to reach its stops does so at ~3.5 t (the
# racer_legs hull is 2.93 t). A heavier lander needs more legs, not a longer
# strut. Hard landings turned out NOT to be the constraint: measured arrivals of
# 6.0 and 10.8 m/s stay upright at 0.20/0.15/0.13 alike (worst nose.z 0.967), and
# the hull tips over at ~15.7 m/s at every travel, so stroke length is not what
# saves a bad landing. (That measurement is a VERTICAL hop -- no horizontal speed,
# so no nose-wheel endo. A geared plane rolling at speed is the opposite case: its
# nose strut's stroke is exactly what saves a gentle landing, see the gear note and
# #1254.) What travel does set is whether the hull rocks on after a
# hop: at 0.2 the same 6 m/s arrival keeps |w| at 0.074 after t=5 s against
# 0.032 at 0.15 (e2e 1158-c; 0.0255 now, after the damper raise below). 1158-a/c
# pin the float and the reserve.
EXTRA_FIELDS["leg"] = {"mass": 40.0, "leg_foot": 0.05, "leg_travel": 0.15,
                       "leg_spring": 60000.0,
                       # leg_damp 8000 -> 10000 (#1257). What it fixes: flight/1158-c's late
                       # window. The hull used to still be rocking at |w| 0.1423 at t=5.2 and only
                       # fell under the case's 0.05 band at t=5.40, with every footpad planted
                       # (11226 of 11266 late [grndlog] rows carry Fn > 0, |Ft|/Fn mean 0.030 and
                       # peak 0.902 against kGrip 0.9). At 10000 the late peak is 0.0255 and the
                       # case is green.
                       # What it is NOT: a damped ringing mode. The rock is a TILT (|wx| dominates,
                       # |wz| mean 0.0018) with a ~0.80 s period, and its envelope is driven, not
                       # exponential -- successive peak ratios are 0.84 / 0.41 / 0.33, so zeta is
                       # 0.03, 0.14 or 0.17 depending on which pair you take. The real effect of
                       # the change is at the SOURCE: max |wx| after t=3.4 s goes 0.2987 -> 0.0126.
                       # And it is not free: the run's TRANSIENT peak |w| goes 0.4941 -> 0.6572
                       # at warp 1, and 1.2274 -> 2.8957 at warp 4, while at warp 10 the damper is
                       # inert (peak |w| 0.4010 for 8000, 10000 and 32000 alike). Suspension
                       # authority running off with the substep is its own question -- filed
                       # as #1266, not answered here.
                       # Rest compression does not move at all (0.087..0.097 across the four legs,
                       # identical at 8000 / 10000 / 32000 -- a damper cannot shift a static
                       # equilibrium), and the hop's peak compression goes DOWN, 0.1470 -> 0.1440
                       # of 0.15.
                       "leg_damp": 10000.0,
                       # leg_float: the DRAWN clearance (#1166), the leg's twin of
                       # wheel_float. Since the mesh telescopes, "travel is the float AND
                       # the landing stroke" -- the sentence this note used to carry, and
                       # the reason #1158 could not have both -- is no longer true.
                       "leg_float": 0.02,
                       "nodes": [{"id": "srf", "pos": [-0.986, 0.0, 2.6],
                                  "dir": [-1.0, 0.0, 0.0], "surface": True}]}

# ladder: mass declared (a climb rail is not hull volume), scaled with length.
# The surface node is the box's hull-side face ANCHORED AT ITS TOP END (#1078):
# matePose places the child's node point at the contact, so the ladder hangs
# down FROM the cursor and can clear an engine stacked under the parent. The
# dir stays -X -- the pose comes from the dir (a +Z dir would stand the ladder
# off a flank wall); clicking a flat bottom cap wants that +Z dir plus a VAB
# surface-node pick, deferred as #1094. Keep in sync with gen_ladder.py's
# defaults (thick 0.1, wide 0.4): node x = -thick/2. top/bottom stack nodes let
# ladders bolt end-to-end exactly; surface attach puts them anywhere.
def ladder_nodes(length):
    hz = length / 2.0
    return [{"id": "srf", "pos": [-0.05, 0.0, hz], "dir": [-1.0, 0.0, 0.0],
             "surface": True},
            {"id": "top", "pos": [0.0, 0.0, hz], "dir": [0.0, 0.0, 1.0]},
            {"id": "bottom", "pos": [0.0, 0.0, -hz], "dir": [0.0, 0.0, -1.0]}]


EXTRA_FIELDS["ladder"] = {"mass": 5.0, "nodes": ladder_nodes(2.0)}
EXTRA_FIELDS["ladder_1m"] = {"mass": 2.5, "nodes": ladder_nodes(1.0)}
EXTRA_FIELDS["ladder_0.5m"] = {"mass": 1.25, "nodes": ladder_nodes(0.5)}

# The panel mounts FLAT on its 2 x 2 m face, not on an edge: the node is the -X face at
# mid-length, x = -thick/2 (gen_ladder.py --thick 0.06). A synthesized node would sit at
# -radius, and this part's radius is half its WIDTH -- the mount would hang in the air.
EXTRA_FIELDS["solar_panel"] = {
    "nodes": [{"id": "srf", "pos": [-0.03, 0.0, 0.0], "dir": [-1.0, 0.0, 0.0],
               "surface": True}]}

# every overlay-art path in the table must name its own asset directory
for _n, _f in EXTRA_FIELDS.items():
    for _k, _pfx in (("shroud", "meshes/"), ("shroud_texture", "textures/"),
                     ("chute_mesh", "meshes/"), ("chute_texture", "textures/"),
                     ("sleeve", "meshes/"), ("sleeve_texture", "textures/")):
        if _k in _f:
            assert _f[_k].startswith(_pfx), _f[_k]
    # ... and no part declares a Cd here, where DRAG_CD would overwrite it
    assert not (set(_f) & (set(DRAG_KEYS) | set(DRAG_SUP_KEYS))), _n


def mesh_geom(mesh_file):
    """(radius, height, volume, planform, extents, bounds, volume_is_shell): half
    largest x/y span, z span, enclosed volume (bounding-cylinder fallback only for a
    genuinely OPEN mesh, e.g. an engine shroud -- volume_is_shell says which happened,
    because an allowance added on top of a fallback volume bills the same interior
    twice), the area of the mesh's x/z footprint, the raw (x, y, z)
    spans, and the (min, max) corners. Off-centre meshes (the landing leg)
    need bounds: their PartDef radius is the SYMMETRISED half-span
    (meshHalfSpan), not half the full span."""
    t = trimesh.load_mesh(os.path.join(REPO_ROOT, "res", mesh_file), process=False)
    # Watertightness is a property of the GEOMETRY, not of how the file happens to
    # split vertices for texture corners. With process=False, a .obj that carries a
    # UV per corner -- every Blender-authored part in res/meshes, and anything with
    # per-face UV islands -- loads as a pile of disconnected faces that reports
    # itself OPEN, so the volume below fell back to the bounding cylinder: the 2 m
    # cone capsule was weighed at 1149.82 kg instead of the 499.82 kg its own mesh
    # encloses, and a cone's bounding cylinder is 3x the cone. Merging first means
    # only genuinely open meshes (an engine shroud) take the fallback.
    t.merge_vertices(merge_tex=True, merge_norm=True)
    ext = t.extents                       # (x, y, z) spans
    radius = max(ext[0], ext[1]) / 2.0
    height = ext[2]
    if t.is_watertight:
        volume = float(t.volume)
        volume_is_shell = True
        # A watertight mesh wound inside-out has a NEGATIVE volume, and volume
        # is what every mass below is minted from. A zero-volume watertight mesh is
        # the other half of the trap: merging the corners of a shell with no
        # thickness -- chute_canopy.obj is a zero-thickness double-sided dome --
        # closes it into something trimesh calls watertight enclosing nothing. It is only ever
        # referenced as chute_mesh, so mesh_geom never sees it today; if it ever
        # becomes a part's own mesh, this fires instead of minting a massless part.
        assert volume > 0.0, mesh_file
    else:
        volume = math.pi * radius * radius * height
        volume_is_shell = False
    return (round(radius, 3), round(height, 3), volume,
            hull_area([(v[0], v[2]) for v in t.vertices]),
            (float(ext[0]), float(ext[1]), float(ext[2])),
            (t.bounds[0].tolist(), t.bounds[1].tolist()),
            volume_is_shell)


def hull_area(pts):
    """Area of the 2D convex hull of (x, y) points: monotone chain + shoelace.
    A plate's footprint (gen_wing.py) is its planform, so this is what a lifting
    surface actually pushes on -- convex hull, so a planform with a notch in it
    would over-declare."""
    p = sorted(set((float(x), float(y)) for x, y in pts))
    if len(p) < 3:
        return 0.0

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    hull = []
    for q in p:
        while len(hull) >= 2 and cross(hull[-2], hull[-1], q) <= 0.0:
            hull.pop()
        hull.append(q)
    k = len(hull) + 1
    for q in reversed(p):
        while len(hull) >= k and cross(hull[-2], hull[-1], q) <= 0.0:
            hull.pop()
        hull.append(q)
    a = 0.0
    for i in range(len(hull) - 1):
        x0, y0 = hull[i]
        x1, y1 = hull[i + 1]
        a += x0 * y1 - x1 * y0
    return abs(a) / 2.0


def plate(name, mesh, extents):
    """Assert a plate part is authored in the frame a surface mount expects:
    thin along Y, so its span is X (outboard -- the synthesized surface node
    sits at -radius, shipdef.h) and its chord is Z (fore-aft -- the parent's
    stack axis, shipdef.cpp surfaceMatingRot). Get this wrong and the numbers
    below stop describing the part: radius is no longer half the span, the
    footprint is no longer the planform, and the plate mounts edge-up. That is
    how a transposed gen_wing.py hid for as long as the wing was square."""
    ex, ey, ez = extents
    assert ey < ex and ey < ez, ("%s (%s): extents %gx%gx%g are not a Y-thin plate"
                                 % (name, mesh, ex, ey, ez))


def clean(x):
    """round to a clean number (ints where whole, else 2 dp)."""
    r = round(float(x), 2)
    return int(r) if abs(r - round(r)) < 1e-9 else r


def ladder_spec(ptype, mesh):
    """The climbable segment (a -> b) + outward hang direction, in the part's
    LOCAL frame -- the "ladder" field src/shipdef.cpp parses and the EVA law
    climbs (reports/ladders2026_11_21). Read off the mesh so a reshaped part
    moves its ladder with it:
      capsule: the bottom 2/3 of the slope at azimuth 0 (+X); b is the hatch
               the kerbal spawns holding, out the slope's outward normal.
      ladder part: the outer (+X) face, opposite the surface node.
      A new crewed type needs its own rule here -- see the gate at the call."""
    t = trimesh.load_mesh(os.path.join(REPO_ROOT, "res", mesh), process=False)
    vs = t.vertices
    if ptype == "ladder":
        hx = max(abs(v[0]) for v in vs)
        hz = max(abs(v[2]) for v in vs)
        a, b, out = [hx, 0.0, -hz], [hx, 0.0, hz], [1.0, 0.0, 0.0]
    elif ptype == "capsule":
        zmin = min(v[2] for v in vs)
        zmax = max(v[2] for v in vs)
        rbot = max(math.hypot(v[0], v[1]) for v in vs if abs(v[2] - zmin) < 1e-6)
        rtop = max(math.hypot(v[0], v[1]) for v in vs if abs(v[2] - zmax) < 1e-6)
        a = [rbot, 0.0, zmin]
        b = [rbot + (rtop - rbot) * 2.0 / 3.0, 0.0, zmin + (zmax - zmin) * 2.0 / 3.0]
        n = [zmax - zmin, 0.0, rbot - rtop]   # perpendicular to the slope, outward
        L = math.sqrt(sum(c * c for c in n))
        out = [c / L for c in n]
    else:   # the call gate asks for capsule/ladder only (#1211 deleted the wide
            # midbody family that used to fall through here)
        raise SystemExit("ladder_spec: no ladder rule for part type %r" % ptype)
    return {"a": [clean(c) for c in a], "b": [clean(c) for c in b],
            "out": [round(c, 4) for c in out]}


# Display-only labels for the UI (behavior still comes from the part fields).
DISPLAY_BASE = {
    "capsule":        "Capsule",
    "reaction_wheel": "Reaction Wheel",
    "battery":        "Battery",
    "rtg":            "RTG",
    "engine":         "Engine",
    "orbital_engine": "Orbital Engine",
    "nuclear_engine": "Nuclear Engine",
    "jet":            "Jet",
    "propeller":      "Propeller",
    "jet_tank":       "Jet Fuel Tank",
    "fuel_tank":      "Fuel Tank",
    "mono_tank":      "Mono Tank",
    "rcs":            "RCS",
    "adapter":        "Adapter",
    "decoupler":      "Decoupler",
    "docking_port":   "Docking Port",
    "nose_cap":       "Nose Cap",
    "nose_cone":      "Nose Cone",
    "kerbal":         "Staff",
    "cargo":          "Cargo Crate",
    "liftbody":       "Lifting Body",
    "materials_pod":  "Materials Pod",
    "barometer":      "Barometer",
    "thermometer":    "Thermometer",
    "wing":           "Wing",
    "rudder":         "Rudder",
    "elevator":       "Elevator",
    "aileron":        "Aileron",
    "chute":          "Parachute",
    "gear":           "Landing Gear",
    "leg":            "Landing Leg",
    "ladder":         "Ladder",
    "solar_panel":    "Solar Panel",
    "fuel_link":      "Fuel Link",
}

def display_name_for(name, ptype, radius, height):
    base = DISPLAY_BASE.get(ptype, name)
    # leg: its declared radius is the symmetrised half-span (off-centre mesh),
    # not the `radius` this function is handed, so a diameter suffix would lie.
    if ptype in ("kerbal", "fuel_link", "barometer", "thermometer", "leg"):
        return base
    # ladder: the length is the size that matters, not the diameter
    if ptype == "ladder":
        return "%s (%sm)" % (base, clean(height))
    if name == "decoupler_radial":
        return "Radial Decoupler"
    if name == "chute_radial":
        return "Radial Parachute"
    if name == "rcs_box":
        # the count comes from the authored bells, so the label cannot rot
        return "RCS box (%d-dir)" % len(EXTRA_FIELDS[name]["rcs_nozzle_dirs"])
    if name == "gear_nose":
        # same mesh as the fixed main gear; the steer is the whole difference, so
        # the label says it -- two rows both reading "Landing Gear" hid it (#1550)
        return "Nose Gear (%sm, steers)" % clean(radius * 2.0)
    if ptype == "adapter":
        m = re.match(r"adapter_r(.*)to(.*)$", name)
        if m:
            return "%s %s to %s" % (base, clean(m.group(1)), clean(m.group(2)))
        return base
    # The straight-walled pods say so: at 2 m a cylinder and the shipped cone are
    # otherwise two palette rows reading "Capsule (2m)" with nothing to tell a
    # player which one takes a docking port flush (#1170). Prefix rule, so a 3 m
    # cylinder inherits the label instead of a per-name exception.
    if name.startswith("capsule_cyl"):
        return "%s (%sm, cylinder)" % (base, clean(radius * 2.0))
    # base name + DIAMETER (radius * 2); tanks also carry height
    d = clean(radius * 2.0)
    # A nose cone's LENGTH is the part: two cones on the same 2 m base differ only in
    # slenderness, and slenderness is exactly what the drag law reads (h/r 2 -> 0.400
    # nose-on, h/r 3 -> 0.198, the shipped caps' h/r 0.50 -> 1.597). Two palette rows
    # both saying "Nose Cone (2m)" would hide the whole decision, the way two pods
    # once both said "Capsule (2m)" (#1170).
    if ptype in ("fuel_tank", "jet_tank", "nose_cone"):
        return "%s (%sm x %sm)" % (base, d, clean(height))
    return "%s (%sm)" % (base, d)


# Surface finish (#1772): named table in src/shipdef.cpp; "paint" is omitted.
GLOSS_FINISH = {"capsule", "nose_cap", "nose_cone", "solar_panel"}
# Bare metal only (#1776): tanks, adapters, decouplers and RTG are painted, so their
# hull paint does not take the metal preset's diffuse fade and read near-black.
METAL_FINISH = {"engine", "orbital_engine", "nuclear_engine", "jet", "propeller",
                "docking_port", "rcs", "gear", "leg", "ladder", "barometer"}
MATTE_FINISH = {"chute", "kerbal"}


def finish_for(ptype):
    if ptype in GLOSS_FINISH:
        return "gloss"
    if ptype in METAL_FINISH:
        return "metal"
    if ptype in MATTE_FINISH:
        return "matte"
    return None


def generate(name, ptype, mesh, texture):
    if ptype == "fuel_link":
        e = {"name": name, "type": ptype, "display_name": "Fuel Link"}
        e.update(EXTRA_FIELDS[name])
        return e

    radius, height, volume, planform, extents, bounds, volume_is_shell = mesh_geom(mesh)
    e = {"name": name, "type": ptype}
    finish = finish_for(ptype)
    if finish is not None:
        e["finish"] = finish
    e.update({
        "display_name": display_name_for(name, ptype, radius, height),
        "mesh": mesh,
        "texture": texture,
    })
    assert mesh.startswith("meshes/"), mesh
    assert texture.startswith("textures/"), texture

    if ptype in ("engine", "orbital_engine", "nuclear_engine"):
        if ptype == "nuclear_engine":
            # nuclear thermal: H2 only (reactor heats hydrogen; no oxidizer)
            thrust = NUCLEAR_THRUST_PER_M2 * radius * radius
            ve = NUCLEAR_EXHAUST_VELOCITY
            mass_per_n = NUCLEAR_MASS_PER_N
            propellant = {"hydrogen": clean(thrust / ve)}
        else:
            thrust = ENGINE_THRUST_PER_M2 * radius * radius
            if ptype == "orbital_engine":
                # 1/3 thrust -> 1/3 mass and 1/3 propellant flow (same ve)
                thrust /= 3.0
            ve = EXHAUST_VELOCITY
            mass_per_n = ENGINE_MASS_PER_N
            # chemical: H2 + LOX, each half the total flow (thrust / ve)
            half = clean(thrust / (2.0 * ve))
            propellant = {"hydrogen": half, "lox": half}
        e["mass"] = clean(thrust * mass_per_n)
        e["radius"] = radius
        e["height"] = height
        e["propellant"] = propellant
        e["exhaust_velocity"] = ve
        if ptype in ("engine", "orbital_engine"):
            e["gimbal_max"] = ENGINE_GIMBAL_MAX
            e["gimbal_rate"] = ENGINE_GIMBAL_RATE
    elif ptype == "jet":
        # jet_fan_thrust is the MACHINE's ceiling on the stream, not an extra force: the
        # law (src/drag.h jetEngine) has one air stream and one push. Burns JET FUEL only
        # -- the air is the oxidizer, and it is metered against what that air can burn.
        intake = clean(JET_INTAKE_PER_M2 * radius * radius)
        # Both the machine and the fuel line are derived from the CLEANED intake, or the
        # rounding leaves a small part bound by its own fan (its ceiling lands under the
        # v_e it ships with) or by its own pump (it caps mid-flight).
        fan = 0.5 * 1.225 * intake * JET_EXH_VEL * JET_EXH_VEL
        e["mass"] = clean(JET_MASS_PER_M2 * radius * radius)
        e["radius"] = radius
        e["height"] = height
        e["propellant"] = {"jetfuel": clean(JET_PUMP_PER_MOUTH * intake)}
        e["exhaust_velocity"] = JET_EXH_VEL
        e["jet"] = True
        e["jet_fan_thrust"] = clean(fan)
        e["jet_intake_area"] = intake
    elif ptype == "propeller":
        # A disc moves air it keeps: no propellant, no exhaust velocity, and no question
        # about what the air is MADE OF (#1605). The two ratings are that law's ceilings;
        # Vehicle::applyPropellers meters the watts against the EC pool.
        e["mass"] = clean(PROP_MASS_AT_R1 * radius * radius)
        e["radius"] = radius
        e["height"] = height
        e["propeller"] = True
        e["prop_thrust"] = clean(PROP_THRUST_AT_R1 * radius * radius)
        e["prop_shaft_power"] = clean(PROP_SHAFT_W_AT_R1 * radius * radius)
        e["prop_area"] = clean(math.pi * radius * radius)
    elif ptype == "fuel_tank":
        capacity = volume * PROP_DENSITY
        dry = volume * TANK_DRY_DENSITY
        half = capacity / 2.0
        # mass = DRY structure; propellant rides `capacity` + effectiveMass
        e["mass"] = clean(dry)
        e["radius"] = radius
        e["height"] = height
        e["capacity"] = {"hydrogen": clean(half), "lox": clean(half)}
    elif ptype == "mono_tank":
        capacity = volume * HYDRAZINE_DENSITY
        dry = volume * TANK_DRY_DENSITY
        e["mass"] = clean(dry)
        e["radius"] = radius
        e["height"] = height
        e["capacity"] = {"hydrazine": clean(capacity)}
    elif ptype == "jet_tank":
        capacity = volume * JET_FUEL_DENSITY
        dry = volume * TANK_DRY_DENSITY
        e["mass"] = clean(dry)
        e["radius"] = radius
        e["height"] = height
        e["capacity"] = {"jetfuel": clean(capacity)}
    elif ptype == "rcs":
        # A box of fixed nozzles scales with nothing: mass, the per-bell rating
        # and the bells themselves are DECLARED (EXTRA_FIELDS), the way the
        # decouplers' are. #1120: the size-scaled round pods that used to fall
        # out of this branch claimed bells on their stack faces.
        declared = EXTRA_FIELDS.get(name)
        if not declared or "mass" not in declared or "rcs_thrust" not in declared:
            raise SystemExit("%s: an rcs part declares its mass, rcs_thrust and "
                             "rcs_nozzle_dirs in EXTRA_FIELDS -- there is no "
                             "size-scaled RCS rating any more (#1120)" % name)
        e["mass"] = clean(declared["mass"])
        e["radius"] = radius
        e["height"] = height
        e["rcs_thrust"] = clean(declared["rcs_thrust"])
    elif ptype in ("decoupler", "docking_port", "barometer", "thermometer", "chute"):
        # mass is declared in EXTRA_FIELDS; radius/height follow the mesh
        e["mass"] = clean(EXTRA_FIELDS[name]["mass"])
        e["radius"] = radius
        e["height"] = height
    elif ptype == "gear":
        # mass + suspension declared (EXTRA_FIELDS); the wheel radius is the
        # mesh's half across-axle extent (the wheel's diameter lies along Y).
        e["mass"] = clean(EXTRA_FIELDS[name]["mass"])
        e["radius"] = radius
        e["height"] = height
        e["wheel_radius"] = clean(extents[1] / 2.0)
    elif ptype == "leg":
        # mass + suspension declared (EXTRA_FIELDS). The leg is authored
        # off-centre (the strut leans -X), so its radius is the SYMMETRISED
        # half-span the catalog pins against (PartDef::meshHalfSpan), not
        # mesh_geom's half-full-span.
        lo, hi = bounds
        e["mass"] = clean(EXTRA_FIELDS[name]["mass"])
        e["radius"] = clean(max(abs(lo[0]), abs(hi[0]), abs(lo[1]), abs(hi[1])))
        e["height"] = height
    elif ptype == "ladder":
        # mass declared (EXTRA_FIELDS); the climb segment is authored below
        e["mass"] = clean(EXTRA_FIELDS[name]["mass"])
        e["radius"] = radius
        e["height"] = height
    elif ptype == "solar_panel":
        # The ladder's flat box, wider. X is the thickness, so the lit face is Y x Z and
        # the part's +X is the collecting normal src/vehicle.cpp dots against the beam.
        # Get the axis wrong and solar_area stops describing the face that sees the sky.
        assert extents[0] < extents[1] and extents[0] < extents[2], (
            name, mesh, "a panel is an X-thin box, like the ladder")
        face = extents[1] * extents[2]
        e["mass"] = clean(face * SOLAR_MASS_PER_M2)
        e["radius"] = radius
        e["height"] = height
        e["solar_area"] = clean(face)
        e["solar_eff"] = SOLAR_CELL_EFF
    elif ptype == "battery":
        active = volume * BATTERY_ACTIVE_DENSITY
        dry = volume * BATTERY_DRY_DENSITY
        e["mass"] = clean(active + dry)
        e["radius"] = radius
        e["height"] = height
        e["capacity"] = {"ec": clean(active * BATTERY_WATTS_PER_KG)}
    elif ptype == "rtg":
        e["mass"] = clean(volume * RTG_DENSITY)
        e["radius"] = radius
        e["height"] = height
        e["power_gen"] = clean(volume * RTG_WATTS_PER_M3)
    elif ptype == "wing":
        plate(name, mesh, extents)
        e["mass"] = clean(volume * WING_DENSITY)
        e["radius"] = radius
        e["height"] = height
        # The mesh's footprint, since that is the plate the air pushes on. The
        # radius*height this replaces is (span/2)*chord, which is exactly right
        # for a tapered planform and half the area of a rectangle (#455).
        e["lift_area"] = clean(planform)
        assert e["lift_area"] > 0, (name, mesh)
        e["cl"] = WING_CL
        e["stall_angle"] = WING_STALL_ANGLE
    elif ptype in ("rudder", "elevator", "aileron"):
        # one steering axis each: rudder=yaw, elevator=pitch, aileron=roll
        plate(name, mesh, extents)
        e["mass"] = clean(volume * RUDDER_DENSITY)
        e["radius"] = radius
        e["height"] = height
        # A fin keeps the authority it had before its mesh got its own shape:
        # 0.5 is a compatibility factor, not a derived one, and #399 (a fin's
        # moment runs many times the ship's wheel budget, growing with v^2) is
        # where that ratio should actually come from.
        e["control_area"] = clean(planform * CONTROL_AREA_FRACTION)
        assert e["control_area"] > 0, (name, mesh)
        e["control_axis"] = {"rudder": "yaw", "elevator": "pitch",
                             "aileron": "roll"}[ptype]
        e["cl_control"] = RUDDER_CL
        e["max_deflection"] = RUDDER_MAX_DEFLECTION
        e["stall_angle"] = CONTROL_STALL_ANGLE
    elif ptype == "kerbal":
        # mass is the DRY body, declared in EXTRA_FIELDS (mesh supplies shape only)
        e["mass"] = clean(EXTRA_FIELDS[name]["mass"])
        e["radius"] = radius
        e["height"] = height
    else:  # capsule / reaction_wheel / adapter / nose_cap / cargo
        outfit = POD_OUTFIT_KG.get(name, 0.0)
        # The allowance rides ON TOP of the shell's own volume, so it needs the shell.
        # On mesh_geom's bounding-cylinder fallback it bills that interior twice, and
        # nothing else here would notice -- capsule_r0.5h1.5 would go 215.59 -> 337.46.
        assert outfit == 0.0 or volume_is_shell, (
            name, "outfit allowance on a fallback volume")
        e["mass"] = clean(volume * MASS_DENSITY[ptype] + outfit)
        e["radius"] = radius
        e["height"] = height
        if ptype == "capsule":
            e["torque"] = clean(CAPSULE_TORQUE_PER_M * radius)
            # A pod's wheel is a housing of three orthogonal drums (#593), not one
            # stacked disc: a single drum levers the stack axis and nothing else, so
            # a coasting capsule could roll and could not point itself.
            e["wheel_axes"] = 3
            # The pod's drums bill like any other wheel's (#596). Before this no
            # capsule had a power_draw, so commanding a pod-only hull added nothing to
            # its drain: the power block's Active row (Game Debug, F1) read 0.0 W, and
            # the pod's own battery fell at life-support rate no matter how hard the
            # stick worked -- the same authority through a wheel block ate the pool
            # that much faster.
            # The two lines below are separate and ride the CREW: life support is
            # always on, and the built-in battery is storage, not a draw.
            e["power_draw"] = clean(WHEEL_DRAW_WATTS_PER_NM * e["torque"])
            # constant life-support draw + small built-in battery, both ~ crew
            crew = EXTRA_FIELDS[name]["crew_capacity"]
            e["power_draw_constant"] = clean(CAPSULE_LIFE_SUPPORT_W_PER_CREW * crew)
            e["capacity"] = {"ec": clean(CAPSULE_BATTERY_WH_PER_CREW * crew)}
        elif ptype == "reaction_wheel":
            e["torque"] = clean(WHEEL_TORQUE_PER_M * radius)
            e["wheel_axes"] = 3   # the same triad housing, one drum per axis
            e["power_draw"] = clean(WHEEL_DRAW_WATTS_PER_NM * e["torque"])

    # The climbable segment: every crew part carries a hatch ladder (invisible,
    # pure data) and the ladder part carries its own. Presence of the field is
    # what makes a part climbable (PartDef::isLadder).
    if ptype in ("capsule", "ladder"):
        e["ladder"] = ladder_spec(ptype, mesh)

    e.update(EXTRA_FIELDS.get(name, {}))
    # #1081: a docking port's SURFACE node is its bottom FLANGE, not the
    # synthesized -X side node. attachSurface opposes the child NODE's dir to
    # the contact normal, so a flange node (dir -Z, along the bore) leaves the
    # bore pointing OUT of the hull it is bolted to; the side node left it
    # tangent. top/bottom stay unflagged: VAB stack snap skips surface nodes
    # (vab.cpp), so flagging the bottom node itself would cost the port its
    # axial stacking -- the flange is a third node, geometrically coincident
    # with bottom. The half-heights are exact binary fractions, so no clean().
    if ptype == "docking_port":
        hz = e["height"] / 2.0
        e["nodes"] = [
            {"id": "top", "pos": [0.0, 0.0, hz], "dir": [0.0, 0.0, 1.0]},
            {"id": "bottom", "pos": [0.0, 0.0, -hz], "dir": [0.0, 0.0, -1.0]},
            {"id": "srf", "pos": [0.0, 0.0, -hz], "dir": [0.0, 0.0, -1.0],
             "surface": True},
        ]
    d = dict(DRAG_CD.get(ptype) or {})
    d.update(DRAG_CD_BY_NAME.get(name, {}))
    if d:
        # A name override sits ON TOP of its type's family, so the family must
        # be complete (a lone override would silently lose a Cd axis).
        assert set(d) == set(DRAG_KEYS), name
        for _k in DRAG_KEYS:
            e[_k] = d[_k]
    sup = DRAG_CD_SUP_BY_NAME.get(name, DRAG_CD_SUP.get(ptype))
    if ptype == "nose_cone":
        # A cone's drag IS its slenderness (2 sin^2 theta), so the family has no
        # family-wide row: each size has to be measured over its own mesh. Without
        # this, a new radius/height pair would silently bill the subsonic guess at
        # every Mach and the family's whole point would evaporate one row at a time.
        assert name in DRAG_CD_SUP_BY_NAME, (name, "measure it: make aero-faceprobe")
    if sup:
        # drag.h joins this set against the subsonic one across the band, so a
        # supersonic family whose subsonic anchors are missing joins against 0.
        assert all(k in d for k in DRAG_KEYS[1:]), name
        assert len(sup) == len(DRAG_SUP_KEYS), (name, sup)
        for _k, _sub_key, _phys in zip(DRAG_SUP_KEYS, DRAG_KEYS[1:], sup):
            # The table holds PHYSICAL cd; the hull bills drag_cd x the anchor, so the
            # division happens here and nowhere else. Cap the flat end (Newtonian's 2.0
            # has no lee suction behind it), floor at the subsonic anchor (a part never
            # gets cheaper by being faster).
            v = min(_phys / DRAG_CD_MULT, DRAG_SUP_PHYS_CAP / DRAG_CD_MULT)
            e[_k] = round(max(v, d[_sub_key]), 3)
    return e


def summary_line(e):
    n = e["name"]
    if "fuel_link" in e:
        return "  %-24s virtual one-way fuel link" % n
    if "chute_area" in e:
        return "  %-24s Cd.A=%5s m^2  mass=%7s" % (n, e["chute_area"], e["mass"])
    if "lift_area" in e:
        return "  %-24s S=%5s  cl=%4s  A_stall=%s  mass=%7s" % (
            n, e["lift_area"], e["cl"], e["stall_angle"], e["mass"])
    if "control_area" in e:
        return "  %-24s S=%5s  cl_c=%4s  axis=%-6s delta_max=%s A_stall=%s  mass=%7s" % (
            n, e["control_area"], e.get("cl_control", 0),
            e.get("control_axis", "pitch"), e["max_deflection"],
            e["stall_angle"], e["mass"])
    if "propellant" in e:
        rate = sum(e["propellant"].values())
        t = rate * e["exhaust_velocity"]
        fuels = " ".join("%s@%.2f" % (k, v) for k, v in e["propellant"].items())
        return "  %-24s T=%8.1fkN  %s  mass=%7s" % (
            n, t / 1e3, fuels, e["mass"])
    if "capacity" in e and "hydrogen" in e["capacity"]:
        c = e["capacity"]["hydrogen"] + e["capacity"].get("lox", 0.0)
        return "  %-24s cap=%8skg  dry=%7skg" % (n, c, e["mass"])
    if "capacity" in e and "jetfuel" in e["capacity"]:
        c = e["capacity"]["jetfuel"]
        return "  %-24s cap=%8skg  dry=%7skg" % (n, c, e["mass"])
    if "capacity" in e and "hydrazine" in e["capacity"]:
        c = e["capacity"]["hydrazine"]
        return "  %-24s cap=%8skg  dry=%7skg" % (n, c, e["mass"])
    if "rcs_thrust" in e:
        return "  %-24s RCS=%7.1fkN  mass=%7s" % (n, e["rcs_thrust"] / 1e3, e["mass"])
    if "power_draw_constant" in e:
        tor = "  torque=%s" % e["torque"] if "torque" in e else ""
        # A pod now has BOTH electrical figures (#596): the constant life-support
        # draw and its drums' active draw. Hiding the second here is how a balance
        # rule the catalog owns stops being visible where it is set.
        dr = "  draw=%dW" % e["power_draw"] if "power_draw" in e else ""
        ec = "  EC=%dWh" % e["capacity"]["ec"] if "capacity" in e and "ec" in e["capacity"] else ""
        return "  %-24s mass=%7s%s%s  const=%dW%s" % (n, e["mass"], tor, dr, e["power_draw_constant"], ec)
    if "capacity" in e and "ec" in e["capacity"]:
        return "  %-24s EC=%6dWh  mass=%7s" % (n, e["capacity"]["ec"], e["mass"])
    if "power_gen" in e:
        return "  %-24s gen=%5dW  mass=%7s" % (n, e["power_gen"], e["mass"])
    tor = "  torque=%s" % e["torque"] if "torque" in e else ""
    draw = "  draw=%dW" % e["power_draw"] if "power_draw" in e else ""
    return "  %-24s mass=%7s%s%s" % (n, e["mass"], tor, draw)


def check(parts, path):
    """Verify the committed parts.json still matches this script."""
    if not os.path.exists(path):
        print(f"MISSING {path}")
        return False
    with open(path) as f:
        committed = json.load(f)
    out = []
    cb = {x["name"]: x for x in committed.get("parts", [])}
    gb = {x["name"]: x for x in parts}
    for name in cb:
        if name not in gb:
            out.append(f"part {name}: in committed file, missing from generated")
    for name in gb:
        if name not in cb:
            out.append(f"part {name}: in generated, missing from committed file")
    # Order too: the array order is this script's to choose and it is the
    # catalog's own order (the VAB palette lists it verbatim), so a
    # hand-reorder of the JSON is drift as well -- same pin as gen_systems.py.
    cn = [x["name"] for x in committed.get("parts", [])]
    gn = [x["name"] for x in parts]
    if cn != gn and sorted(cn) == sorted(gn):
        out.append("parts: same names in a different order")
    for name in cb:
        if name in gb and cb[name] != gb[name]:
            for k in sorted(set(cb[name]) | set(gb[name])):
                if cb[name].get(k) != gb[name].get(k):
                    out.append(f"{name}.{k}: committed={cb[name].get(k)!r} "
                               f"generated={gb[name].get(k)!r}")
    # Text too, not just parsed values: the layout (key order, 12 vs 12.0, one
    # nozzle bell per line) is this script's to choose as well, and a
    # parsed-only check would stay green while a regenerate churned the file.
    with open(path) as f:
        if f.read() != dump_parts(parts) + "\n":
            out.append("text: regenerating parts.json would change its layout")
    if out:
        print(f"DRIFT   {path}:")
        for line in out:
            print(f"    {line}")
        return False
    print(f"OK      {path}")
    return True


def dump_parts(parts):
    """The catalog as text. indent=2 would spread a nozzle's [x, y, z] over five
    lines, so each integer triple is put back on one -- the committed file's
    shape, so regenerating it is a no-op."""
    text = json.dumps({"parts": parts}, indent=2)
    return re.sub(r"\[\s+(-?\d+),\s+(-?\d+),\s+(-?\d+)\s+\]",
                  lambda m: "[%s, %s, %s]" % m.groups(), text)


ASSET_KEYS = ("mesh", "texture", "chute_mesh", "chute_texture",
              "shroud", "shroud_texture")


def check_assets(parts):
    """Every asset the catalog names has to exist in res/. A wrong string here is
    invisible until the part renders black in the VAB, and the art pins
    (check_mesh_pins.py) only weigh files that are already named correctly."""
    for p in parts:
        for k in ASSET_KEYS:
            v = p.get(k)
            if v is not None:
                assert os.path.exists(os.path.join(REPO_ROOT, "res", v)), \
                    "part %s names res/%s, which is not in the tree" % (p["name"], v)


def body_lift_ledger(parts, verbose=False):
    """R1's exit criterion, checked where the catalogue is authored (#1141, #1383).

    A hull part -- anything with no lift_area and no control_area -- lifts only if it
    opts in with `body_lift`. 2 of the 75 do. The other 73 have to be REFUSED on the
    record: an unexplained zero and a decided zero read the same in parts.json, and the
    next person cannot tell a family nobody looked at from a family the measurements
    turned down. So every hull def is either opted in or covered by a BODY_LIFT_REFUSAL
    family row naming the ticket that owes it a number.

    Returns the problems; main() asserts the list is empty, because this is the
    generator's own completeness rather than an asset a painter edits by hand."""
    hull = [e for e in parts if not (e.get("lift_area") or e.get("control_area"))]
    opted = [e for e in hull if e.get("body_lift")]
    refused = [e for e in hull if not e.get("body_lift")]
    problems = []
    unexplained = sorted({e["type"] for e in refused} - set(BODY_LIFT_REFUSAL))
    if unexplained:
        problems.append("hull families with neither body_lift nor a refusal reason: %s"
                        % ", ".join(unexplained))
    # Same failure mode as the DRAG_CD dead-key guards: a family row whose type stopped
    # matching a part is a reason that stopped being read.
    dead = sorted(set(BODY_LIFT_REFUSAL) - {e["type"] for e in hull})
    if dead:
        problems.append("BODY_LIFT_REFUSAL names types that are not hull defs: %s" % ", ".join(dead))
    opted_in = len(opted)
    with_reason = len([e for e in refused if e["type"] in BODY_LIFT_REFUSAL])
    bare = sorted({e["name"] for e in refused if e["type"] not in BODY_LIFT_REFUSAL})
    line = ("body_lift ledger: %d/%d hull defs accounted -- %d opted in, %d refused with a"
            " named reason" % (opted_in + with_reason, len(hull), opted_in, with_reason))
    if bare:
        line += ", %d with NO reason: %s" % (len(bare), ", ".join(bare))
    print(line)
    if verbose:
        for t in sorted({e["type"] for e in opted}):
            mine = [e for e in opted if e["type"] == t]
            print("  opted in  %-16s %2d  body_lift %s -- fitted as a PAIR against the drag"
                  " anchors (#1107), reproduced by test_aerosweep"
                  % (t, len(mine), ", ".join(str(e["body_lift"]) for e in mine)))
        for t in sorted({e["type"] for e in refused}):
            n = len([e for e in refused if e["type"] == t])
            print("  refuses   %-16s %2d  %s" % (t, n, BODY_LIFT_REFUSAL.get(t, "*** none ***")))
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=os.path.join(REPO_ROOT, "res", "data", "parts.json"),
                    help="output parts.json (default: res/data/parts.json)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the catalog table without writing")
    ap.add_argument("--check", action="store_true",
                    help="verify the committed parts.json still matches this "
                         "script, without writing anything")
    ap.add_argument("--strict", action="store_true",
                    help="with --check, exit non-zero on drift. Default is advisory "
                         "(caveat, exit 0): the numbers get hand-edited too, and this is a "
                         "two-person project, not a release pipeline.")
    ap.add_argument("--body-lift-ledger", action="store_true",
                    help="print the per-family body_lift ledger (which hull defs may "
                         "lift, and the ticket that refuses the rest) instead of one "
                         "summary line")
    a = ap.parse_args()

    parts = [generate(*p) for p in PARTS]
    check_assets(parts)

    # A renamed or dropped pod would otherwise shed its allowance in silence: the hull
    # loses 121.87 kg at its nose and the next person chases the flight model instead of
    # the catalogue (#1203 is what that chase looks like).
    unauthored = sorted(set(POD_OUTFIT_KG) - {e["name"] for e in parts})
    assert not unauthored, "POD_OUTFIT_KG names parts that do not exist: %s" % unauthored

    # Same failure mode, wider net: an override dict whose key stopped matching a part
    # is never consulted, and the part silently reverts to its type's family -- a Cd
    # number that vanished rather than a loud error. #1208 collapsed ten identical Cd
    # dicts into one, which makes exactly this mistake easier to make.
    named = {e["name"] for e in parts}
    for _tbl, _what in ((EXTRA_FIELDS, "EXTRA_FIELDS"),
                        (DRAG_CD_BY_NAME, "DRAG_CD_BY_NAME"),
                        (DRAG_CD_SUP_BY_NAME, "DRAG_CD_SUP_BY_NAME")):
        dead = sorted(set(_tbl) - named)
        assert not dead, "%s names parts that do not exist: %s" % (_what, dead)
    kind = {p[1] for p in PARTS}
    for _tbl, _what in ((DRAG_CD, "DRAG_CD"), (DRAG_CD_SUP, "DRAG_CD_SUP")):
        dead = sorted(set(_tbl) - kind)
        assert not dead, "%s names part types that do not exist: %s" % (_what, dead)

    # R1's exit criterion: the catalogue states WHICH hull parts may lift and who refused
    # the rest, so "nobody looked at this family" cannot hide inside a zero.
    ledger = body_lift_ledger(parts, verbose=a.body_lift_ledger)
    assert not ledger, "; ".join(ledger)

    if a.check:
        ok = check(parts, a.out)
        if not ok and not a.strict:
            print("caveat: parts.json drifted from gen_parts.py -- advisory, not a build "
                  "failure. Reconcile by hand or run 'python3 utils/art/gen_parts.py' "
                  "(it overwrites the JSON). --strict reddens this.")
        raise SystemExit(0 if (ok or not a.strict) else 1)

    print("generated catalog: %d parts" % len(parts))
    print("(Isp = EXHAUST_VELOCITY/9.81 = %.0f s; propellant = %.0f kg/m^3)" % (
        EXHAUST_VELOCITY / 9.81, PROP_DENSITY))
    for e in parts:
        print(summary_line(e))

    if a.dry_run:
        print("\n[dry-run] not writing %s" % a.out)
        return

    with open(a.out, "w") as f:
        f.write(dump_parts(parts))
        f.write("\n")
    print("\nwrote %s" % a.out)


if __name__ == "__main__":
    main()

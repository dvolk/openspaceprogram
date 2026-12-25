// scenario.h -- the spawn scenario's data and its pure lookups, lifted out of
// vehicle.h/vehicle.cpp (#1685 P3). ScenarioDef is what a --startship / VAB row
// authors; SpawnPlace is what it asks about the bed's place and state; the table
// and its four accessors are pure over this data -- no world, no Game, no Bullet --
// so tests pin them by hand. bed_refusal (the world-aware "can this bed fly here"
// law) stays with the aero bridge in vehicle.cpp: it asks dragAtm about the body's
// air, so it is not pure over this data and would drag the whole bridge in here.
#pragma once

#include <cmath>      // std::isnan: SpawnPlace's asked() predicates
#include <cstddef>    // size_t: the enumerate accessors
#include <string>     // std::string: scenario_by_name

#include "equirect.h"  // kNoCoord: SpawnPlace's "not asked" sentinel

/* What a start ship asked about its AIR bed's place: lat/lon and/or alt_m
   [m MSL, the datum every spawn log's alt_asl speaks]. kNoCoord = "not asked" --
   test with isnan(), never ==. Degrees are the body's ROTATING frame (equirect.h
   is the ONE (lat,lon)->dir law), so the point means "here on the map, now".
   It places a BED, not a pose: the bed keeps its altitude and speed, turns so its
   circle passes over the point. alt_m replaces the authored height via the same
   circular-orbit law; on_pad and ellipse beds refuse the asks
   (build_start_vehicles). */
struct SpawnPlace {
    double lat_deg = kNoCoord;
    double lon_deg = kNoCoord;
    double alt_m = kNoCoord;
    /* The bed's STATE as well as its place (#1220). speed_mps: AIR-relative on a
       bed that reads air, frame-relative on one that reads none. heading/pitch aim
       the NOSE and the PATH together in the local horizon frame (heading N->E), so
       pitch alone can never make an angle of attack; roll/yaw/aoa turn the HULL
       only, afterwards (yaw about up, then bank, then incidence about +X), in
       player-readable signs -- +aoa puts the nose above the flow, the same sign as
       drag.h's alpha. All six ride a CIRCULAR bed, like alt_. */
    double speed_mps = kNoCoord;
    double heading_deg = kNoCoord;
    double pitch_deg = kNoCoord;
    double roll_deg = kNoCoord;
    double yaw_deg = kNoCoord;
    double aoa_deg = kNoCoord;
    /* Where to STAND the bed, relative to where it stands (#1251): metres, signed,
       in the bed's own frame (ahead = its velocity -- ROOT frame, so not track-
       prograde on a spinning body; up = radial; side = cross(up, ahead)). Moves
       the PLACE, not the STATE: the hull keeps the bed's velocity and drifts off
       the circle like any formation offset; a load-keyed bed (#693) re-bills its
       speed at the stood-off height. Refused on ellipse beds, and on pad beds
       except orbital sites (dock-local axes there). Height rules are answered at
       the NEW radius in build_start_vehicles. */
    double off_ahead_m = kNoCoord;
    double off_side_m = kNoCoord;
    double off_up_m = kNoCoord;
    bool asked() const { return !std::isnan(lat_deg); }
    bool altAsked() const { return !std::isnan(alt_m); }
    bool offsetAsked() const { return !std::isnan(off_ahead_m) || !std::isnan(off_side_m)
                                    || !std::isnan(off_up_m); }
    bool speedAsked() const { return !std::isnan(speed_mps); }
    bool stateAsked() const {
        return speedAsked() || !std::isnan(heading_deg) || !std::isnan(pitch_deg)
            || !std::isnan(roll_deg) || !std::isnan(yaw_deg) || !std::isnan(aoa_deg);
    }
    /* heading/pitch aim the PATH, and the nose rides it; roll/yaw/aoa turn the hull
       inside whichever path the bed settled on. They are separate predicates on purpose:
       asking only roll=20 must bank an orbit bed about its prograde nose, not drag the
       nose to local north just because no heading was typed. */
    bool pathAsked() const { return !std::isnan(heading_deg) || !std::isnan(pitch_deg); }
};

/* Starting scenario (a CLI choice). Pad beds are set up in main; orbit beds are
   circular about the home body; ellipse-* and escape-* set their own apsides and
   speed; abs_r pins an ABSOLUTE radius.
   The three fields WITHOUT a default member initializer -- name, dev_only,
   ell_phase -- are the ones a kScenarios row must state (#715): omitting one is
   the only -Wmissing-field-initializers this table can emit (#991). The runtime
   nets are the durable ones -- check_vab_gate() and check_ellipse_beds() ask about
   rows off the table, and spawn_vehicle() asserts what a row must mean. */
struct ScenarioDef {
    const char *name;
    /* Dev-only beds stay out of the VAB dropdown unless --dev-scenarios. The name
       resolves either way: this gates the picker, not the scenario. WRITE IT ON
       EVERY ROW (#715): it has NO default member initializer on purpose, so a row
       that omits it -- handing a dev bed to the player -- is the warning this struct
       still emits. check_vab_gate() is the net. */
    bool dev_only;
    bool on_pad = false;
    double alt_frac = 0.0; // circular: fraction of the near-body shell (rot SOI -
                           // TerrainBody::seaLevelRadius()), or of the atmosphere
                           // top if atmo_frac
    bool polar = false;
    int ell_phase;   // -1: circular; 0: periapsis; 1: apoapsis; 2: 90 deg.
                     // Deliberately no default: 0 is periapsis, not circular, so
                     // an omitted one is a wrong bed rather than a plain one.
    double peri_alt = 0.0; // ellipse: periapsis ABOVE MEAN SEA LEVEL (m), i.e. a
                           // radius minus TerrainBody::seaLevelRadius() (#404)
    double apo_alt = 0.0;  // ellipse: apoapsis above mean sea level (m)
    double esc_frac = 0.0; // escape: launch speed in local escape velocities (0 = not escape)
    double abs_r = 0.0;    // > 0: absolute circular-orbit radius from the body
                           // centre (m), overriding alt_frac
    bool atmo_frac = false; // alt_frac scales the atmosphere top() instead, so
                     // the flying beds land in their science band
    /* Which plane a non-polar orbit bed sits in (#182). False (default) is the
       body's RAIL plane, where its system-file rails live; true is its EQUATOR. */
    bool eq_plane = false;
    /* Circular beds only: the bed's speed as a fraction of circular speed
       MEASURED IN THE RESOLVED FRAME, so on a body's rotational frame it is a
       fraction of AIRSPEED -- applying the fraction to the INERTIAL circular speed
       instead leaves Kerbin's slow bed with 16 m/s of air: a drop, not a start.
       0 (default) = circular, which is what makes an in-atmosphere bed hold its
       altitude band with no lift at all (#99) -- and why every flying bed enters at
       km/s, a re-entry slam. A slow fraction instead starts level, in air, at a
       fraction of that body's orbital speed: scale-free, never escape anywhere, but
       above stall on a thick atmosphere and under it on a thin one. Which body to
       spawn over is the dev's call (#451). It ignores the ship: lift is the ship's
       problem. */
    double speed_frac = 0.0;
    /* Circular beds only, INSTEAD of speed_frac: the bed's AIR-RELATIVE speed set by
       the AIRFRAME's lift rather than the body's gravity (#693). The authored number
       is a LOAD -- q / g [kg/m^2] -- and the bed's dynamic pressure is
       load x airGravity(body, alt), so the speed is sqrt(2 q / rho(alt)).
       Why a LOAD and not a q: a wing's trim condition is q = m g/(S CL), so q
       carries the PLANET's g and only q/g is the airframe's own number; one authored
       q would be right near Kerbin and off by g_body/9.81 everywhere. A gravity
       fraction cannot do this either: it survives neither an air-profile change
       (#686) nor a bed-height change (#682). Height invariance is only true SUBSONIC
       (liftSlopeMach and waveCd bite past M ~1). Still a bed, not a flight computer:
       the load belongs to ONE reference hull, and a hull-derived load needs a trim
       AoA no code has yet (#569). Needs air at the bed radius; a body without it
       refuses rather than dividing by zero. */
    double speed_load = 0.0;
    /* NB: there is deliberately no authored angle of attack here. A bed is a
       position + velocity, and a stable hull rotates to its own zero-moment AoA
       inside a second (#569 measured: an 8 deg tip is gone by t=2 s). What decides
       trim is the airframe's incidence or trim, not the bed's spawn attitude. The
       Spawn line prints the launch AoA anyway: it reads 0.0 BY CONSTRUCTION
       (faceAlong points the nose along the velocity), so it is a canary for wind
       or for a bed that does author an attitude, never a trim readout. */
};

/* Look up a scenario by name; throws if unknown. */
const ScenarioDef *scenario_by_name(const std::string &name);

// Enumerate the scenario table (the VAB dropdown); index < scenario_count().
size_t scenario_count();
const char *scenario_name_at(size_t i);
bool scenario_dev_only_at(size_t i);

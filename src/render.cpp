// render.cpp -- the 3D pass: state half, then paint half. See render.h.
#include "render.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <numbers>
#include <cstdlib>
#include <GL/glew.h>   // glBlendFunc / glLineWidth / the GL enums

#include "angmath.h"  // acosUnit: the one acos(clamp) spelling (#622)
#include "billboard.h"
#include "constants.h"  // kNodeAnRgb/kNodeDnRgb (the plane overlay's node ticks)
#include "gimbal.h"     // gimbalRot (the plume swings with the gimballed thrust)
#include "mesh.h"
#include "orbit.h"
#include "physics.h"   // debug_draw
#include "shader.h"
#include "skybox.h"
#include "surfmap.h"   // surfmapCompute (the M key's surface map)
#include "texture.h"

// GLM's gtx extensions hard-error without this.
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/projection.hpp>    // glm::proj
#include <glm/gtx/vector_angle.hpp>  // glm::orientedAngle
#include <glm/gtc/quaternion.hpp>    // dquat / slerp / mat3_cast (the camera frame blend)

// Small-angle rotation (a is ~1e-3 rad): R ~= I + [a]x.
static glm::dmat3 shakeRot(const glm::dvec3 &a) {
    return glm::dmat3(1.0, a.z, -a.y,
                      -a.z, 1.0, a.x,
                      a.y, -a.x, 1.0);
}

/* Camera shake: the felt g's set an amplitude, low-passed toward random
   targets. Orbit camera on the ship only; --cam-shake scales it. */
static void camShakeStep(Game &g, Vehicle *ship) {
    double a = 0.0;
    if(g.time_accel > 0 && !ship->onRails) {
        a = ship->feltAccel();
    }
    // Steady below the threshold; above it the amplitude grows and saturates.
    const bool active = a > 1.0
        && g.args.cam_shake > 0.0
        && g.camera->mode == CAM_ORBIT
        && g.focusTargets[g.focusBody].body == nullptr;
    const double target = active
        ? (double)g.args.cam_shake * std::min(0.15, (a - 1.0) * 0.008)
        : 0.0;
    // Wall-clock time constant for a player: the rumble rate must not scale with
    // render fps. Under --sim-steps the step is the tick, which makes the draw
    // count and these numbers tick-determined -- the camera pose, and so the
    // terrain LOD it asks for, replays (#475).
    const double frame_dt = g.smoothingDt(g.shake_last_ms);
    const double tau = 0.05;    // s
    const double alpha = frame_dt > 0.0 ? 1.0 - std::exp(-frame_dt / tau) : 1.0;
    const double wobble = 0.02;  // rad of basis jitter per metre of offset
    for(int i = 0; i < 3; i++) {
        const double ro = g.shakeRand();
        const double ra = g.shakeRand();
        g.shake_off[i] += alpha * (ro * target - g.shake_off[i]);
        g.shake_ang[i] += alpha * (ra * target * wobble - g.shake_ang[i]);
    }
    // --shake-log: felt accel + live amplitude at the --orbit-interval cadence.
    // Under --sim-steps both the gate AND the numbers above follow the tick, so a
    // scripted run replays its camera pose. In the wall-clock mode the payload
    // still tracks frame rate: pin the row count, not the amplitudes (#475).
    if(g.args.shake_log) {
        if(g.logDue(kGateShake, g.logClockMs(), g.orbit_log_interval_ms)) {
            printf("[shakelog] t=%.3fs a=%.3f m/s2 amp=%.4f m "
                   "off=[%+.4f %+.4f %+.4f]\n",
                   g.time, a, target,
                   g.shake_off.x, g.shake_off.y, g.shake_off.z);
            fflush(stdout);
        }
    }
}

// No camera state -- every scene can fill it, even the ones that paint no
// world (#235).
void updateShipView(Game &g) {
    Vehicle *ship = g.ship;
    if(ship == nullptr) {
        g.hud.view.ship = nullptr;
        /* The struct's rule is that an unfilled snapshot reads zeros (game.h:126),
           and these booleans are the only fields here that a later frame ACTS on:
           a true left over from the ship that just went would light the flight
           markers for nobody. */
        g.hud.view.prograde_ok = false;
        g.hud.view.normal_ok = false;
        g.hud.view.radial_ok = false;
        g.hud.view.marker_h_hat = glm::dvec3(0.0);
        g.hud.view.marker_radial_hat = glm::dvec3(0.0);
        return;
    }
    ShipView &view = g.hud.view;
    view.ship = ship;
    double &mu = view.mu;
    glm::dvec3 &pos = view.pos;
    glm::dvec3 &vel = view.vel;
    glm::dvec3 &orbit_pos = view.orbit_pos;
    glm::dvec3 &orbit_vel = view.orbit_vel;
    glm::dvec3 &marker_vel = view.marker_vel;
    glm::dvec3 &surf_pos = view.surf_pos;
    glm::dvec3 &surf_vel = view.surf_vel;
    OrbitElements &o = view.o;
    PlaneAngles &plane = view.plane;
    double &distance = view.distance;
    double &speed = view.speed;
    glm::dvec3 &up = view.up;
    glm::dvec3 &facing = view.facing;
    glm::dvec3 &facing_dir = view.facing_dir;
    glm::dvec3 &vel_dir = view.vel_dir;
    glm::dvec3 &air_dir = view.air_dir;
    double &alt_asl = view.alt_asl;
    double &alt_agl = view.alt_agl;
    double &ver_speed = view.ver_speed;
    double &hor_speed2 = view.hor_speed2;
    double &heading = view.heading;
    double &pitch = view.pitch;
    double &roll = view.roll;
    double &latitude = view.latitude;
    double &longitude = view.longitude;
    TimeSeries &energy_series = view.energy_series;
    TimeSeries &angmom_series = view.angmom_series;

    const glm::dvec3 com = ship->get_center_of_mass();

    mu = ship->m_parent->mu;
    pos = com;
    vel = ship->GetVel();

    // The orbit conic lives in the body's INERTIAL (non-rotating) frame -- what
    // the spawn/switching code targets. comStateIn is the ONE spelling of the
    // lift (stasis + origin motion), valid from the rot frame and from a
    // building bubble alike (#850).
    orbit_pos = pos;
    orbit_vel = vel;
    marker_vel = vel;
    Frame *bodyInertial = ship->m_parent->frame;
    assert(bodyInertial != nullptr);
    /* The way BACK, because three of the ship's readouts are computed on the conic and
       drawn in the frame the hull lives in: marker_vel, marker_h_hat and
       marker_radial_hat. One spelling of it, since spelling it out three times
       slightly differently is #892's bug in miniature. The node being rotated against is
       the same one Vehicle::slewTargetDir walks to (frame->getNonRotFrame()), which is what
       lets the drawn markers and SAS aim at one line -- drawOrbitPlane asserts it too. */
    assert(ship->frame == nullptr || bodyInertial == ship->frame->getNonRotFrame());
    auto lift = [ship, bodyInertial](glm::dvec3 v) {
        return ship->frame != bodyInertial
             ? glm::transpose(ship->frame->GetOrientRelTo(bodyInertial)) * v
             : v;
    };
    if(ship->frame != bodyInertial) {
        ship->comStateIn(bodyInertial, orbit_pos, orbit_vel);
        // And back into this frame, so the flight markers can point along the
        // conic while being drawn in the frame they live in.
        marker_vel = lift(orbit_vel);
    }

    // Surface-relative state: position/velocity in the ROTATING frame.
    surf_pos = pos;
    surf_vel = vel;

    Frame *bodyRot = ship->m_parent->rot_frame;
    if(bodyRot != nullptr && ship->frame != bodyRot) {
        ship->comStateIn(bodyRot, surf_pos, surf_vel);
    }

    o = computeOrbitElements(orbit_pos, orbit_vel, mu);
    /* Plane angles measured in the plane the orbit map is drawing, so the
       numbers match the picture (#171). The plane itself is stored too: the 3D
       orbital-plane overlay draws this one, so the rings and the readout cannot
       describe different planes. The target's normal comes from the planner, so
       the map's "Target orbit" slot is the same target the transfer is aimed
       at -- one target, one plane, everywhere. */
    view.target_h_hat = glm::dvec3(0.0);
    view.target_plane_ok = g.xferPlanner.targetPlaneNormal(ship->m_parent->frame,
                                                           view.target_h_hat);
    view.ref_plane = uiRefPlane(ship->m_parent->frame, o.h_hat,
                                view.target_h_hat, g.map.plane);
    plane = orbitPlaneAngles(o, view.ref_plane);
    distance = o.distance;
    speed = o.speed;
    /* The altitude pair, off the same conic radius the ORBITAL window prints
       (a rotation preserves length, so the radius needs no frame care). The
       DIRECTION does: GetTerrainHeight and SurfaceColor answer for a point on the
       body, so they want the rotating frame (terrain.h:194) -- which is surf_pos,
       the same direction the lat/lon below is taken from. It used to be pos, and
       for a hull in the INERTIAL frame (railed, or high enough to be) those two
       differ by however far the body has turned: Kerbin carries the ground ~175
       m/s, so a minute of coasting is 100 km of ground the height is read from.
       The pair is also computed once now, for the SURFACE window, [surfinfo] and
       the recorder (#674), instead of each reader doing its own arithmetic. */
    alt_asl = distance - ship->m_parent->seaLevelRadius();
    alt_agl = distance - ship->m_parent->GetTerrainHeight(glm::normalize(surf_pos));

    // Telemetry: conserved 2-body constants (drift = integrator error,
    // steps = burns/staging).
    energy_series.push(g.time, o.energy);
    angmom_series.push(g.time, o.ang_momentum);

    /* The attitude the HUD's heading/pitch/roll and the chase basis are read in is the
       ship's OWN axes -- attitudeRef(), the frame the stick and the slew laws turn the
       hull in (#573). `controller` is where the crew sits: read these in a
       surface-mounted wheel's frame and the numbers describe a rotation no key asked
       for (res/ships/sideways_wheel.json: --att-log pitches, the HUD yaws). */
    const glm::dmat3 shipAxes = ship->attitudeBasis();   // [port, up, nose]
    up = shipAxes[1];
    facing = shipAxes[2];

    facing_dir = glm::normalize(facing);
    /* vel_dir is the CONIC's prograde: the direction the HUD's prograde marker
       points at (paintWorld's prograde/retrograde pair) and what --plane-log prints
       as prg=. It has been the number behind the ORBITAL window's Prg/Rtg rows too,
       until those rows went away on 2026_11_06. A grounded ship has one -- the
       ground's own motion -- which is why this reads marker_vel and not vel: vel is
       the frame-relative velocity, and on the pad that is zero.
       The two flags are for the states with nothing to point at (#870). A hull at
       rest on a world that does not turn, or parked on a pole pad (the 870 fixture's
       polar_pad -- #1133 brought Kerbin's shipped pad back at 88.8 deg, where the
       ground still moves 3.66 m/s, so only the fixture reaches this state) where
       |omega x r| vanishes, has a conic speed of contact-solver residue: NOT zero,
       so normalize answers a unit vector and the HUD prints a confident bearing that
       wanders degrees between consecutive rows of the same log. Exactly zero -- the
       shape an unfilled ShipView used to hand over -- is worse still: glm's
       normalize is v * inversesqrt(dot(v,v)), and NaN then reaches [orbinfo] and the
       marker matrices in paintWorld. */
    view.prograde_ok = conicPrograde(marker_vel, vel_dir);
    /* The +/- normal markers and [planelog]'s nrm= take the plane from the CONIC,
       not from cross(pos, marker_vel). That cross product looks equivalent, and for
       a frame centred on the body it is -- but a #850 building bubble's origin is
       the BUILDING, so for a hull on a station deck it is the hull's few-metre offset
       from its own deck crossed with the station's orbital velocity: large, non-zero,
       and nowhere near the plane whose ring the overlay draws beside it. o.h_hat is
       the conic's own normal -- exactly zero when the state is radial (orbit.h) --
       lifted into this frame the way drawOrbitPlane lifts it.
       What gates it is orbit.h's conicNormalOk, not the 0.5 this used to test: h_hat is
       unit or exactly zero by construction, so `dot(h, h) > 0.5` was a test for exactly
       zero, and the near-radial state is not near zero -- it is r |v| sin(gamma) with a
       vanishing sin(gamma), which is a large number made of noise (#900). The floor is
       the tangential speed h/r, which is also what the paragraph above argues for; it
       lives in orbit.h so the autopilot, [ascent]'s inc_eq and this marker all ask the
       same question the same way. The speed floor gates it too: a plane needs a velocity
       to be a plane OF, and below kConicSpeedFloor that velocity is the integrator's
       residue. */
    glm::dvec3 h = lift(o.h_hat);
    view.normal_ok = view.prograde_ok && conicNormalOk(o.ang_momentum, o.distance);
    view.marker_h_hat = view.normal_ok ? h : glm::dvec3(0.0);
    /* The +/- RADIAL pair takes the same lift as the normal above, for the same reason
       (game.h, #892). For a frame centred on the body, pos and orbit_pos point the same
       way and this is a no-op; a #850 building bubble's origin is the BUILDING, and there
       pos is the hull's offset from the building, which points wherever the hull happens
       to sit rather than at the planet. At the one shipped bubble bed the two answers
       agree: the dock parks the hull 50 m along its local -Z, and for a body-fixed dock
       that IS the vertical (measured 1e-5 rad apart early in a flight, 2.8e-4 rad by
       t=30s as the hull walks off the dock on the relative Clohessy-Wilshire dynamics --
       under a milliradian either way, so the player sees no change today). What is being
       fixed is the rule; e2e/fixtures/systems/892-spin-pad.json authors the bed that
       separates them, a bubble whose deck tips at 2 deg/s while the planet stays put.
       radial_ok is only "there is a radius to take a direction from": unlike the plane
       above, this direction needs no noise floor, and its job is to keep a zero vector
       away from Billboard::Draw, whose normalize would answer NaN. */
    view.radial_ok = std::isfinite(distance) && distance > 0.0;
    view.marker_radial_hat = view.radial_ok ? lift(orbit_pos / distance) : glm::dvec3(0.0);

    /* Air-relative prograde (#498). Vehicle::airRelativeVel is the vector the drag
       law itself answers to and it comes back in THIS frame, so the marker and the
       forces cannot describe different directions -- which is the point of adding
       it: marker_vel is the CONIC's velocity, and inside an atmosphere on a
       rotating body that is mostly the ground's own motion (~175 m/s at Kerbin sea
       level), so a plane flying dead on the air (Beta 0.0 the whole flight) has its
       green prograde 16 deg off the nose and no instrument that says so.
       airDensityAtCom is the authored shell -- 0 above the top, 0 on a body with no
       atmosphere -- so the direction exists exactly where it means something, and
       kAoAFlowFloor is the aero's own "this flow has a direction" test, the same
       one the AoA readout dashes on: a parked ship's ~1e-4 m/s of jitter would
       otherwise hand the marker a random heading. */
    view.air_vel = ship->airRelativeVel(com);
    const double air_v = glm::length(view.air_vel);
    view.air_dir_valid = ship->airDensityAtCom() > 0.0
                      && std::isfinite(air_v) && air_v >= kAoAFlowFloor;
    air_dir = view.air_dir_valid ? view.air_vel / air_v : glm::dvec3(0.0);

    // heading/pitch/roll are SURFACE-relative: measured against the ground's
    // north/east in the rotating frame.
    glm::dvec3 surf_facing = facing;
    glm::dvec3 surf_up_axis = up;
    if(ship->frame->isRotFrame() == false and ship->frame->hasRotFrame() == true) {
        Frame *rot = ship->frame->getRotFrame();
        surf_facing = ship->frame->GetOrientRelTo(rot) * facing;
        surf_up_axis = ship->frame->GetOrientRelTo(rot) * up;
    }

    const glm::dvec3 surf_up = glm::normalize(surf_pos);
    /* equirect.h's ONE local-horizontal basis, in this rotating frame: east is the
       direction of INCREASING longitude, which the map, the rails and the wind
       (#688) all mean by east. Spelling it locally as cross(up, north) pointed it
       at DECREASING longitude -- west -- and mirrored the heading below east-west
       (#713): a hull cruising east along lat 0 read hdg=275.7 while its own lon
       grew from 0.006 to 0.028 deg. The helpers also hold at a pole, where the old
       projection collapsed projectVecOntoPlane((0,1,0), up) to the zero vector and
       normalize() handed back NaN (glm's normalize is v * inversesqrt(dot(v,v))),
       straight into the Hdg: row and into tick.cpp's s.hdg. */
    const glm::dvec3 surf_east = equirectEast(surf_up);
    const glm::dvec3 surf_north = equirectNorth(surf_up, surf_east);

    ver_speed = glm::dot(surf_vel, surf_up); // m/s, + = climbing
    hor_speed2 = glm::length(projectVecOntoPlane(surf_vel, surf_up)); // m/s
    /* The flight-path angle (#675), and deliberately NOT the pair above over the
       same horizon: this is the CONIC's angle (orbit.h), the one the ascent law
       steers and a loss plot is scored against, while ver_speed/hor_speed2 are what
       the ground sees go past. On Kerbin those two disagree by the ground's own
       175 m/s, which is exactly why the row says which one it printed. NaN is not a
       zero here: a hull with no velocity above orbit.h's floor has no angle, and
       [rec] dashes the column rather than plotting the contact solver's residue. */
    view.flight_path = flightPathAngle(o);

    const glm::dvec3 groundHed = glm::normalize(projectVecOntoPlane(surf_facing, surf_up));

    const double hedNorth = glm::dot(groundHed, surf_north);
    const double hedEast = glm::dot(groundHed, surf_east);
    heading = wrapAngleToPositive(atan2(hedEast, hedNorth));

    /* asin of a dot of two unit vectors, so the fp-drift case is real: the dot can
       land at 1 + 1 ulp and asin of that is a NaN straight into the navball's
       pitch. Unclamped, this was the same defect angmath.h describes (#622). */
    pitch = asinUnit(glm::dot(surf_up, surf_facing));
    roll =
        glm::orientedAngle(glm::normalize(projectVecOntoPlane(-surf_pos, glm::normalize(surf_facing))),
                           glm::normalize(-surf_up_axis),
                           glm::normalize(surf_facing));

    const glm::dvec3 dir = glm::normalize(surf_pos);

    equirectLonLat(dir, longitude, latitude);
}

/* Fake star-field exposure: no HDR headroom, so the brightest stars land at the
   sun's own value. Fade the sky toward g.sky_dim while the sun is inside a cone
   of half-angle g.sky_dim_cone around the view axis (a fixed angle, not the
   frustum) AND the ship is lit. g.sky_dim >= 1 disables it. */
static float skyGain(Game &g, Frame *rf, TerrainBody *sun, Camera *camera,
                     TerrainBody *localBody, const glm::dvec3 &lit_at) {
    if(g.sky_dim >= 1.0f) { return 1.0f; }
    const glm::dvec3 cam_p = camera->GetPos();
    const glm::dvec3 sun_p = sun->frame->GetPositionRelTo(rf);
    const double sun_d = glm::length(sun_p - cam_p);
    if(sun_d <= 0.0) { return 1.0f; }   // inside the star: nothing to fade to
    const glm::dvec3 sun_dir = (sun_p - cam_p) / sun_d;

    // Smooth 1 -> 0 as x rises from lo to hi.
    auto fade = [](double lo, double hi, double x) {
        const double t = std::clamp((hi - x) / (hi - lo), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    };
    // Angle to the sun's NEAR limb: a wide sun is "in view" before its centre
    // reaches the cone.
    const double axl = acosUnit(glm::dot(sun_dir, glm::normalize(camera->GetForward())));
    /* Not the drift case: inside the sun radius/sun_d is genuinely > 1 and the
       clamp is saying "the whole sky is the sun", which is what asinUnit does too. */
    const double limb = axl - asinUnit(sun->radius / sun_d);
    // Game stores the cone in degrees (the CLI and Settings units).
    const double cone = glm::radians((double)g.sky_dim_cone);
    const double in_view = fade(cone, cone * 2.5, limb);

    // "Lit" is the hull's own shadow ray, so the sky fades when the parts flip
    // to night. A centre-hemisphere test is NOT the visible horizon. Sample at
    // the ship's COM, not the frame origin (off-rails it sits at the parent's
    // centre).
    double lit = 1.0;
    if(localBody && localBody->frame) {
        lit = ComputeTerrainShadow(localBody, rf, lit_at, sun) > 0.5f ? 1.0 : 0.0;
    }
    // Both inputs are hard tests, so low-pass the fade. Wall-clock seconds for a
    // player: a sim-time tau would race at high time accel. Under --sim-steps the
    // tick is the step, so [skydim] replays too (#475).
    const double target = in_view * lit;
    const double frame_dt = g.smoothingDt(g.sky_fade_last_ms);
    const double tau = 0.4;
    const double alpha = frame_dt > 0.0 ? 1.0 - std::exp(-frame_dt / tau) : 1.0;
    g.sky_fade += alpha * (target - g.sky_fade);
    const double t = g.sky_fade;
    const float gain = (float)(1.0 + (g.sky_dim - 1.0) * t);
    // --sky-dim-log: the fade's inputs, tunable from the command line. Gate AND
    // fade follow the tick under --sim-steps, so the rows replay; in the
    // wall-clock mode fade=/gain= still track frame rate (#475).
    if(g.args.sky_dim_log && g.logDue(kGateSkyDim, g.logClockMs(), 200)) {
        std::printf("[skydim] t=%.1fs sun_off=%.1f limb=%.1f in_view=%.2f "
                    "lit=%.2f fade=%.2f gain=%.3f\n", g.time,
                    axl * 180.0 / std::numbers::pi,
                    limb * 180.0 / std::numbers::pi, in_view, lit, t, gain);
        std::fflush(stdout);
    }
    return gain;
}

/* The ship-side half of the state pass: g.hud.view, the transfer planner, the P/M
   one-shots. `com` is the caller's, already taken this frame for the camera.
   Re-taking it costs nothing -- get_center_of_mass() is O(1) (comPos() reads the
   hull body's cached centre, it does not walk the part tree) -- so
   updateShipView() taking its own is not a second bill. */
static void refreshShipState(Game &g, const glm::dvec3 &com) {
    updateShipView(g);

    g.xferPlanner.update(com, g.hud.view.vel);

    // P one-shot: set in poll_events, run here where the planner and this
    // frame's snapshot both exist.
    if(g.xferPlanner.pc_compute_requested) {
        g.xferPlanner.porkchopCompute();
        g.xferPlanner.pc_compute_requested = false;
    }

    // M one-shot, same pattern as P; the sweep runs on the background worker.
    if(g.surfmap.compute_requested) {
        surfmapCompute(g);
        g.surfmap.compute_requested = false;
    }
}

/* Local vertical at the flown ship, in the render frame: the bubble's deck
   normal inside a SoI bubble, the parent's radial everywhere else. This is the
   ONE spelling of that choice: the EVA orbit basis below asks for it too, so
   the frame the camera builds and the frame #876's roll=/pole= are measured in
   cannot drift apart. normalize(COM) is the wrong ask inside a bubble: that
   origin is the building, metres away, so the "radial" swings as the ship
   taxies across the deck.
   False -- no local vertical -- without a ship (the title view) and with a body
   focus: then the turntable's basis is the body's spin frame, and a ship-radial
   number next to it explains nothing. Also false at the frame origin with no
   bubble, where there is no radial to take; callers keep their own fallback. */
static bool focusLocalVertical(Game &g, glm::dvec3 &lv) {
    Vehicle *ship = g.ship;
    assert(g.focusBody >= 0 && g.focusBody < (int)g.focusTargets.size());
    if(ship == nullptr || g.focusTargets[g.focusBody].body != nullptr) { return false; }
    if(ship->frame->building != nullptr) {
        lv = glm::dvec3(0.0, 0.0, 1.0);
        return true;
    }
    const glm::dvec3 com = ship->get_center_of_mass();
    const double r2 = glm::length2(com);
    if(r2 < 1e-9) { return false; }   // sitting on the frame origin: no radial
    lv = com / std::sqrt(r2);
    return true;
}

/* North-up tangent basis with ẑ = up, in the orbit camera's column order
   [back, right, up]. The azimuth anchor is a WORLD axis rather than anything on
   the hull: a vessel resting with a lateral axis in the sky has no heading to
   anchor to, and whichever projection happens to survive would jump as the hull
   tips. That is the shape the EVA basis has used since #850. It does flip which
   world axis anchors the azimuth where the local vertical crosses this frame's
   Y (|up.y| > 0.9, so ~64 deg body latitude), which a rover driving poleward
   would see snap; left as found, since a snapped azimuth is a far smaller
   offence than a rolling one. */
static glm::dmat3 tangentRef(const glm::dvec3 &up) {
    const glm::dvec3 ref_dir = (std::fabs(up.y) > 0.9)
        ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
    const glm::dvec3 right = glm::normalize(ref_dir - up * glm::dot(ref_dir, up));
    return glm::dmat3(glm::cross(right, up), right, up);
}

/* Blend two turntable bases, taking the rotation between them the short way and
   scaling it by t. Both arguments must be orthonormal with det +1, which is what
   glm's quat(mat3) wants -- the attitude basis is [nose, right, up] with
   cross(nose, right) = up, and tangentRef builds its back column by cross(). A
   mixture (attitudeRef against a transposed basis, say) still yields a matrix,
   just a skewed one that mat3_cast hides, hence the assert.
   Known edge, left alone: at t ~ 0.5 with the two bases near ANTIPODAL (a hull
   resting on its nose), slerp's axis is unstable and the frame flips. That needs
   a grounded inverted hull caught mid-blend. */
static glm::dmat3 blendRef(const glm::dmat3 &a, const glm::dmat3 &b, double t) {
    assert(glm::determinant(a) > 0.5 && glm::determinant(b) > 0.5);
    if(t <= 0.0) { return a; }
    if(t >= 1.0) { return b; }
    const glm::dquat qa(a), qb(b);
    return glm::mat3_cast(glm::slerp(qa, qb, t));
}

/* Metres the ground-locked camera keeps above the deck before the turntable
   stops it. */
static constexpr double kCamDeckClearanceM = 1.0;

/* How far the turntable may take the camera below the ground frame's plane, rad:
   it descends until it is kCamDeckClearanceM above the deck the SHIP stands on
   and no further. Angles, because that is what the turntable speaks: at the
   pad's 10 m it is a worm's-eye view a metre off the deck. Zooming out does not
   buy more sky either -- the stop is an angle, so the camera's height above that
   deck stays at the clearance at any distance, because Camera::ComputeView()
   re-applies the live stop every frame instead of only on the drag that set it.
   Scaled by w so a frame the hull still holds keeps the pole stop; Camera owns
   the kPitchLimit cap. A hull whose COM sits below kCamDeckClearanceM (a low
   rover) stops AT the COM plane rather than a metre above it: the clamp measures
   the ship, not the terrain.
   Only the deck under the ship: terrain under the CAMERA stays #916. */
static double deckPitchLimit(Vehicle *ship, const glm::dvec3 &lv,
                             double distance, double w) {
    double h_com;      // the ship's COM above the deck it rests on
    if(ship->frame->building != nullptr) {
        h_com = ship->get_center_of_mass().z;    // the bubble's deck is z = 0
    } else {
        const double r = glm::length(ship->get_center_of_mass());
        h_com = r - (double)ship->m_parent->GetTerrainHeight(glm::vec3(lv));
    }
    const double room = (h_com - kCamDeckClearanceM) / distance;
    return Camera::kPitchLimit * (1.0 - w)
         + std::asin(std::clamp(room, 0.0, 1.0)) * w;
}

/* The ground-frame weight for a ship-focus turntable: 1 = north-up surface
   frame, 0 = the hull's own attitude. Damped so a bouncy landing cannot snap
   the frame, and snapped rather than eased on a ship's first framing (a paused
   boot must not open on a frame that then slides; a vessel switch must not
   inherit whoever was flown before).
   Keyed on the game's own isGrounded() -- within kShipGroundBand of the surface
   AND under kShipGroundSpeed m/s, the same tolerance science calls Landed --
   not on an altitude band: a hull parked slow and low is exactly the one whose
   horizon should not spin when you pan.
   But isGrounded() is a tolerance, and the camera is a loud surface: an apex at
   38 m where the hull briefly crawls under kShipGroundSpeed reads grounded, and
   blending on the raw reading swung the view ~60 deg around the ship and back
   inside 1.5 s. So the latch is sticky in and instant out -- the surface frame
   engages only once the hull has sat still for kCamSettleS, while handing the
   frame back to the hull waits for nothing. Once engaged, staying grounded
   keeps it: the timer gates ENTRY, not ownership. */
static constexpr double kCamSettleS = 2.0;

static double groundFrameWeight(Game &g, Vehicle *ship) {
    if(ship != g.cam_ground_ship) {
        g.cam_ground_ship = ship;
        g.cam_ground_w = -1.0;        // sentinel: snap this frame
        g.cam_ground_still = 0.0;
        g.cam_ground_on = false;
    }
    const bool grounded = ship->isGrounded();
    const double dt = g.smoothingDt(g.cam_ground_w_ms);
    if(!grounded) {
        g.cam_ground_still = 0.0;
        g.cam_ground_on = false;
    } else {
        g.cam_ground_still += dt;
        // First framing of this hull opens as found; after that, entry needs
        // the settle.
        if(g.cam_ground_w < 0.0 || g.cam_ground_still >= kCamSettleS) {
            g.cam_ground_on = true;
        }
    }
    const double target = g.cam_ground_on ? 1.0 : 0.0;
    if(g.cam_ground_w < 0.0) {
        g.cam_ground_w = target;
    } else {
        g.cam_ground_w += (target - g.cam_ground_w) * (1.0 - std::exp(-dt / 0.4));
    }
    return g.cam_ground_w;
}

/* State half of the 3D pass (#212). The terrain LOD owns the ground's Bullet
   collision bodies, so skipping it changes collision outcomes, not just
   pixels (#24). */
void refreshWorld(Game &g) {
    Vehicle *ship = g.ship;
    // Render frame: the ship's frame, or the home body's when there is no ship.
    Frame *rf = ship ? ship->frame : g.home->frame;
    // The body "we're on": the LOD and the --terrain-log key on it.
    TerrainBody *localBody = ship ? ship->m_parent : g.home;
    const std::vector<TerrainBody *> &planets = g.sys.bodies;
    Camera *camera = g.camera;

    /* The orbit basis takes the ship's attitude whenever the focus is the
       "ship" entry, which exists only while a ship is active
       (Game::syncShipFocus). Invariants, not inputs to handle (#208). */
    assert(g.focusBody >= 0 && g.focusBody < (int)g.focusTargets.size());
    assert(g.focusTargets[g.focusBody].body != nullptr || ship != nullptr);

    const glm::dvec3 com = ship ? ship->get_center_of_mass() : glm::dvec3(0.0);
    // --cam-log's gf=: this frame's ground-frame weight, -1 = no turntable
    // framing happened (free/first person, or a body focus).
    double cam_gf = -1.0;
    /* The focused body's spin orientation and pole, written by the body-focus
       branch below and read again by --cam-log. Hoisted rather than re-derived
       there because the log wants the SAME frame the view was built from, and a
       second GetOrientRelTo()/spinAxisRelTo() is a second spelling of the pole
       to drift out of agreement (#1301). Left identity when the focus is a ship,
       where both dash. */
    glm::dmat3 focusSpin(1.0);
    glm::dvec3 focusPole(0.0);
    // First person: eye at the controller's top (stack +Z face), along the
    // nose.
    if(camera->mode == CAM_FIRST) {
        if(ship && !ship->isEva() && ship->controller != nullptr
           && ship->controller->def != nullptr) {
            const Part *c = ship->controller;
            const glm::dvec3 nose = ship->partAxis(c, 2);
            camera->pos = ship->partPos(c) + nose * (c->def->height * 0.5);
            camera->forward = nose;
            camera->up = ship->partAxis(c, 1);
        } else {
            // No cockpit to ride (EVA / shipless): fall back to orbit.
            camera->toOrbit(g.focusWorldPos(g.focusBody));
        }
    }

    if(camera->mode == CAM_ORBIT) {
        camera->Follow(g.focusWorldPos(g.focusBody));
        // The orbit offset lives in this orientation: the ship's attitude when
        // focused on the ship, the body's equatorial frame when on a body.
        if(g.focusTargets[g.focusBody].body == nullptr) {
            /* A ship focus owns the whole sky again: the deck stop (#876) only
               narrows the +side, so the -side goes back to the pole. Writing
               this once here, rather than beside each downLimit below, is what
               keeps a backdrop's narrow band (#1301) from surviving the switch
               into a flight. */
            camera->upLimit = Camera::kPitchLimit;
            if(ship->isEva()) {
                // North-up on the kerbal's up, tangent plane from the WORLD
                // axes: the frame's orient spins with the planet, and the
                // kerbal's own axes would feed back into its attitude law.
                // Away from a building that up IS the line from the body centre;
                // in a building bubble the direction from the frame ORIGIN is
                // meaningless (the origin is the building, metres away, and
                // the direction swings as the kerbal walks -- the camera
                // rolls): use the bubble's +Z, the deck normal, as the stable
                // up (#850). Note this is the one place the game deliberately
                // does NOT want ShipView::marker_radial_hat: a marker wants the
                // planet and a camera wants something that does not roll.
                // The deck-normal-vs-radial choice itself lives in
                // focusLocalVertical, which #876's numbers measure against.
                glm::dvec3 cam_up(0.0, 0.0, 1.0);
                focusLocalVertical(g, cam_up);
                camera->ref = tangentRef(cam_up);
                camera->downLimit = Camera::kPitchLimit;
                // Not a measured weight: an EVA kerbal is north-up always, so
                // there is nothing to blend and no deck to stop at -- #850
                // lives with the pole stop. gf= prints 1 so a case can tell
                // "surface frame" from "no framing ran".
                cam_gf = 1.0;
            } else {
            /* The orbit camera wants ref as [its azimuth-0 column, the column
               90 deg CCW from it, up], and pos = focus + ref x-hat * distance at
               yaw 0 (camera.h:41-53). What is fed below is (nose, port, up) --
               attitudeBasis() columns are [port, up, nose], NOT [right, up, nose]
               (vehicle.cpp:6066). So yaw 0 parks the camera in front of the hull
               and a right-drag walks it toward the port side, which is not what
               "back, right" was meant to give: #1365 measures it on
               flying-cruise (fwd = -nose on every gf=0 row) and asks for eyes.
               Nose-as-up is deliberate, though: swapping it for the up column
               trades the pitch and yaw responses.
               Attitude is the right frame in the air, and wrong on the pad --
               this column is the ship's LATERAL axis 1, so the turntable's pole
               lands on the horizon. While the hull is grounded, lean toward the
               same north-up basis the EVA branch above builds; see
               groundFrameWeight (#876). */
            const glm::dmat3 sa = ship->attitudeBasis();
            const glm::dmat3 attRef(sa[2],   // azimuth 0 = the nose (see above)
                                    sa[0],   // 90 deg from it = port
                                    sa[1]);  // up
            const double w = groundFrameWeight(g, ship);
            glm::dvec3 lv;
            // Below ~0.005 the slerp is under any visible rotation, so skip
            // the blend and the terrain sample with it.
            if(w < 0.005 || !focusLocalVertical(g, lv)) {
                camera->ref = attRef;
                camera->downLimit = Camera::kPitchLimit;
            } else {
                camera->ref = blendRef(attRef, tangentRef(lv), w);
                camera->downLimit = deckPitchLimit(ship, lv, camera->distance, w);
            }
            cam_gf = w;
            }
        } else {
            TerrainBody *b = g.focusTargets[g.focusBody].body;
            /* A body focus is the title / space-center backdrop: the whole globe
               in frame, nobody steering. The turntable's up is ref's THIRD
               column, so the basis has to be built around the pole. A body's spin
               axis is local +Y (frame.h) while its meshes are authored about local
               +Z, so the spin frame's own orient carries the pole in its SECOND
               column -- handing that over straight made the backdrop orbit on its
               side: the pole lay across the frame, the terminator ran diagonally,
               and orbitPitch sat at its stop at every park (#1301).
               Build the frame FROM spinAxisRelTo() -- the ONE spelling of "the
               body's pole", which carries a moon's tilt out of initial_orient --
               rather than permuting the spin frame's columns by hand. The frame is
               right-handed because mer x (pole x mer) = pole for a unit mer
               perpendicular to the pole, and pitch 0 then stands over the equator
               with north up. */
            const glm::dmat3 spin = b->frame->getRotFrame()->GetOrientRelTo(rf);
            const glm::dvec3 pole = b->frame->spinAxisRelTo(rf);
            /* The backdrop does not ride the spin frame exactly: it is turned back
               about the pole by this angle per second of SIM time, so the surface
               creeps through the frame instead of one meridian standing frozen
               while only the terminator moves -- which is what scene.cpp has
               always claimed the scene does.
               It is a RATE, not a fraction of the spin, and it is not a small lag:
               every shipped body turns at <= 3.3e-4 rad/s (Kerbin 2.916e-4), so
               0.03 rad/s is a counter-rotation of the camera's own. It laps the
               body in ~209 s of sim time, which at the 2-radius framing sweeps a
               point on the equator across the visible disc -- 60 deg of surface
               arc, since the limb sits at asin(1/2) -- in ~35 s, terminator
               included (see the --sky-dim-log sweep: sun_off runs a full circle).
               Sim time is deliberate: a warped backdrop keeps the world's clock,
               exactly as the terminator does.
               A taste figure, pinned by e2e render/1301-a, so re-tuning is a
               deliberate edit rather than a silent one. */
            constexpr double kBackdropDriftRadS = 0.03;
            const glm::dvec3 mer =
                glm::dmat3(glm::rotate(-kBackdropDriftRadS * g.time, pole)) * spin[0];
            camera->ref = glm::dmat3(mer, glm::cross(pole, mer), pole);
            // Tripwire on the two facts the frame is built from: the pole is the
            // pole (unit) and the drift is about it (mer stays in the equatorial
            // plane). Either failing means the backdrop is back on its side.
            assert(glm::length(pole) > 0.999 && glm::dot(pole, mer) < 1e-9);
            focusSpin = spin;
            focusPole = pole;
            /* The band, both ways: over a whole globe the pole is something to
               look AT, not somewhere the camera is allowed to stand, so a drag
               stays near the equatorial plane (#1301). ±20 deg reaches mid-
               latitude weather and the limb; it does NOT bring a pole into view,
               which at this framing would need the camera 60 deg off the equator
               (the disc already shows 30 deg of surface arc). */
            camera->downLimit = Camera::kBackdropPitchBand;
            camera->upLimit = Camera::kBackdropPitchBand;
        }
    }

    // Camera shake: shift the focus point and wobble the orbit basis.
    if(ship) { camShakeStep(g, ship); }
    // The basis the caller chose, before the wobble goes on it: that is the
    // frame #876's measurements are about, not the one the view ends up with.
    const glm::dmat3 base_ref = camera->ref;
    if(camera->mode == CAM_ORBIT && ship &&
       g.focusTargets[g.focusBody].body == nullptr) {
        camera->focusPoint += g.shake_off;
        camera->ref = shakeRot(g.shake_ang) * camera->ref;
    }

    // Render frame origin = the ship's COM, so the float32 cast works on
    // ship-relative numbers. Draw sites shift by -renderOrigin.
    camera->renderOrigin = com;
    camera->ComputeView();

    // The cache GeoPatch::Draw composes into its modelview (terrain.cpp).
    for(auto&& planet : planets) {
        planet->transform = planet->frame->GetBodyDrawTransform(rf);
    }

    for(auto&& planet : planets) {
        // LOD may post async subdivision jobs; their continuations run in
        // jobs.poll() BEFORE the paint pass draws. --terrain-sync builds them
        // inline instead, which is what makes the counts below pinnable.
        planet->Update(camera, g.args.terrain_px, g.jobs, g.args.terrain_sync);

        /* --terrain-log: the local body's tree as the LOD just left it.
           deep_off is the camera-to-nearest-deepest-leaf distance; collision
           counts leaves with a Bullet body (#24). Under --sim-steps the camera
           that drives the LOD replays, so the tree REQUESTS the same set of
           patches; what is still machine-dependent is when the workers hand the
           geometry and colliders back, so patch/collision COUNTS are not
           pinn-able in a scripted run yet (#475) -- unless --terrain-sync built
           them inline, which lands each one in the frame that asked for it. */
        if(g.args.terrain_log && planet == localBody && planet->ready) {
            const Uint32 now_ms = g.logClockMs();
            if(g.logDue(kGateTerrain, now_ms, g.orbit_log_interval_ms)) {
                const TerrainLodStats s =
                    planet->lodStats(planet->CameraInBodyFrame(camera));
                printf("[terrain] t=%.1fs body=\"%s\" patches=%d deepest=%d "
                       "max_depth=%d collision=%d deep_off=%.6g m "
                       "cam_r=%.6g m\n",
                       g.time, planet->name.c_str(), s.patches, s.deepest,
                       planet->max_depth, s.collision, s.deep_off, s.cam_r);
                fflush(stdout);
            }
        }
    }

    refreshShipState(g, com);

    /* --cam-log: the camera as this frame left it, so a --sim-mouse drag that
       never reached the camera cannot pass silently. rmb=, mmb= and cap= are
       the gates in events.cpp's mouse handlers: a right-button drag only looks
       when rmb is armed AND imgui is not capturing the mouse, and an aim pan
       likewise needs mmb armed -- so a case can tell "the gesture was swallowed"
       from "the camera ignored it". Under --sim-steps the rows AND the pose
       replay (the shake steps on the tick, #475); in the wall-clock mode the
       pose still tracks frame rate, so pin which rows print rather than their
       numbers. */
    if(g.args.cam_log) {
        const Uint32 now_ms = g.logClockMs();
        if(g.logDue(kGateCam, now_ms, g.orbit_log_interval_ms)) {
            const char *mode = camera->mode == CAM_ORBIT ? "orbit"
                             : camera->mode == CAM_FREE  ? "free" : "first";
            /* #876's complaints are not in yaw/pitch/dist: those say where the
               turntable is, not whether the picture reads. The fields here are
               measured against the local vertical (the deck normal in a bubble,
               the parent's radial outside it):
                 up    the camera's up, in the render frame.
                 lv    that local vertical.
                 roll  lv in the camera basis: 0 deg = screen up IS world up,
                       +-90 = the horizon runs up the screen, +-180 = the world
                       is upside down. Ill-conditioned when the view line runs
                       along lv -- straight down the mast, where the picture has
                       no horizon at all -- so read it at a side view.
                 pole  the turntable's yaw axis (ref Z, before the wobble)
                       against lv: ~0 = a left/right drag sweeps the horizon,
                       ~90 = it rolls the image about the view line while fwd
                       barely moves. A landed rocket sat at 90 before #876's
                       blend; gf= is what moved it.
                 ax1   the same yaw axis against the HULL's lateral axis 1:
                       0 deg = the hull holds the turntable, 90 deg = the
                       surface frame does. pole needs the hull to stay in a
                       known pose to mean anything (a hop's arc drifts it a few
                       degrees); ax1 says which frame is in charge either way.
                 spin  a body focus's pole=: the turntable's yaw axis against the
                       FOCUSED body's spin axis, deg. pole dashes there (a body
                       focus has no local vertical), so this is the backdrop's
                       alignment number: 0 = standing over the equator with the
                       pole up, 90 = the globe on its side (#1301).
                 lon   the camera's longitude IN that body's equatorial frame,
                       deg: 0 = the body's prime meridian faces the camera. The
                       backdrop drift made readable -- a fixed yaw with lon
                       advancing is the surface creeping through the frame; lon
                       frozen means the camera corotates and only the terminator
                       moves (#1301).
                 gf    the ground-frame weight this frame: 1 = the turntable
                       lives in the north-up surface frame, 0 = the hull's
                       attitude holds it, dash where no framing ran (free or
                       first person, a body focus).
                 camh  camera height above the horizontal plane THROUGH THE
                       SHIP'S COM. Negative is below that plane, not below the
                       terrain -- a ship's own alt_agl is in [surfinfo].
                 pan   the aim offset, rad (#919): MMB drags it, a tap zeroes
                       it. The camera does not move -- this is where it LOOKS,
                       off the line to the focus. Clamped to the frame edge per
                       axis (fov/2 and its aspect partner), so the subject can
                       reach the border but never leave the screen.
                 aim   where that leaves the focus on screen: its angular offset
                       from the view line in the camera basis, deg, +x right and
                       +y up. 0 0 is dead centre. The pan is measured in the
                       view's own basis, rebuilt every frame, so aim is unchanged
                       by a yaw orbit or a zoom -- the subject keeps its pixel
                       place while the world moves behind it -- and it is
                       unchanged by the hull's pose too, which is what lets a
                       case pin the gesture rather than the framing. Note that
                       the pan IS the view, so aim is a restatement of it in
                       screen terms (aim_y = -panPitch, aim_x =
                       atan(tan(panYaw)/cos(panPitch))) -- it confirms where the
                       subject landed, but it cannot contradict a broken up/right
                       the way a screen-space measurement could.
               lv/roll/pole/camh dash when there is no local vertical to measure
               against (no ship, or a body focus); spin is the other way round --
               it needs a body focus, so it dashes for a ship. pole, gf and pin
               dash in free or first person too: there ref and orbitPitch are
               whatever the last orbit frame left, not what built this view.
               pin= says the pitch clamp is holding -- the only reason a drag
               would print unchanged yaw/pitch. hi and lo are the live stops it
               is held to: the deck while gf is up, the pole while it is not, and
               a narrow band both ways over a backdrop body (#1301).
               ComputeView() pulls the pitch back inside them every frame, so a
               row can sit AT a stop but never past it. Meaningless unless
               mode=orbit. */
            glm::dvec3 lv;
            const bool orbit = camera->mode == CAM_ORBIT;
            const bool have_lv = focusLocalVertical(g, lv);
            const double rad2deg = 180.0 / std::numbers::pi;
            const double roll_deg = have_lv
                ? std::atan2(glm::dot(lv, camera->right), glm::dot(lv, camera->up)) * rad2deg
                : 0.0;
            const double pole_deg = have_lv && orbit
                ? acosUnit(glm::dot(base_ref[2], lv)) * rad2deg
                : 0.0;
            const double ax1_deg = have_lv && orbit
                ? acosUnit(glm::dot(base_ref[2], ship->attitudeBasis()[1])) * rad2deg
                : 0.0;
            /* #1301: the backdrop's version of pole=. A body focus has no local
               vertical, so pole= dashes exactly where the backdrop needs an
               up-alignment number: this is the angle between the turntable's up
               and the FOCUSED body's spin axis. 0 deg = standing over the
               equator with the pole up; 90 deg = the backdrop lying on its side,
               which is what handing the turntable the spin frame's own basis
               produced. */
            const TerrainBody *camFocusBody = g.focusTargets[g.focusBody].body;
            const double spin_deg = orbit && camFocusBody
                ? acosUnit(glm::dot(base_ref[2], focusPole)) * rad2deg
                : 0.0;
            /* The camera's longitude IN the focused body's equatorial frame: 0
               when the body's prime meridian faces the camera. This is the
               backdrop drift made visible -- with the player's yaw untouched it
               advances at kBackdropDriftRadS, which is the surface creeping
               through the frame. spin[] and the pole are the same frame the view
               was built from (hoisted in the body-focus branch), and -spin[2] is
               the direction 90 deg along the spin from spin[0] -- cross(pole,
               spin[0]) -- so no second derivation of the pole is needed here. The
               ±20 deg band keeps the projection off the pole, where the azimuth is
               undefined. */
            double lon_deg = 0.0;
            if(orbit && camFocusBody) {
                const glm::dvec3 off =
                    camera->GetPos() - g.focusWorldPos(g.focusBody);
                lon_deg = std::atan2(glm::dot(off, -focusSpin[2]),
                                     glm::dot(off, focusSpin[0])) * rad2deg;
            }
            const double camh = have_lv ? glm::dot(camera->GetPos() - com, lv) : 0.0;
            char lv_s[32], roll_s[16], pole_s[16], spin_s[16], lon_s[16], ax1_s[16], camh_s[32], gf_s[8], pin_s[8];
            if(have_lv) {
                snprintf(lv_s, sizeof lv_s, "%+.4f %+.4f %+.4f", lv.x, lv.y, lv.z);
                snprintf(roll_s, sizeof roll_s, "%+.1f deg", roll_deg);
                snprintf(camh_s, sizeof camh_s, "%+.1f m", camh);
            } else {
                snprintf(lv_s, sizeof lv_s, "-");
                snprintf(roll_s, sizeof roll_s, "-");
                snprintf(camh_s, sizeof camh_s, "-");
            }
            if(have_lv && orbit) {
                snprintf(pole_s, sizeof pole_s, "%+.1f deg", pole_deg);
                snprintf(ax1_s, sizeof ax1_s, "%+.1f deg", ax1_deg);
            } else {
                snprintf(pole_s, sizeof pole_s, "-");
                snprintf(ax1_s, sizeof ax1_s, "-");
            }
            if(orbit && camFocusBody) {
                snprintf(spin_s, sizeof spin_s, "%+.1f deg", spin_deg);
                snprintf(lon_s, sizeof lon_s, "%+.1f deg", lon_deg);
            } else {
                snprintf(spin_s, sizeof spin_s, "-");
                snprintf(lon_s, sizeof lon_s, "-");
            }
            if(orbit && cam_gf >= 0.0) {
                snprintf(gf_s, sizeof gf_s, "%+.3f", cam_gf);
            } else {
                snprintf(gf_s, sizeof gf_s, "-");
            }
            /* #919's pan=/aim=. aim is the focus's offset from the view line in
               the camera's own basis: camera->right and camera->up come out of
               buildView orthonormal, and focusPoint is the point the position
               was built around (shake offset included), so a row that panned
               reads a moved aim and an UNmoved position -- dist, yaw, pitch and
               camh all unchanged. */
            char pan_s[32], aim_s[32];
            if(orbit) {
                snprintf(pan_s, sizeof pan_s, "[%+.5f %+.5f]",
                         camera->panYaw, camera->panPitch);
                const glm::dvec3 tof = camera->focusPoint - camera->GetPos();
                if(glm::length2(tof) < 1e-9) {
                    snprintf(aim_s, sizeof aim_s, "-");
                } else {
                    const glm::dvec3 s = glm::normalize(tof);
                    const double along = glm::dot(s, camera->forward);
                    snprintf(aim_s, sizeof aim_s, "[%+.1f %+.1f]",
                             std::atan2(glm::dot(s, camera->right), along) * rad2deg,
                             std::atan2(glm::dot(s, camera->up), along) * rad2deg);
                }
            } else {
                snprintf(pan_s, sizeof pan_s, "-");
                snprintf(aim_s, sizeof aim_s, "-");
            }
            const double hiStop = camera->orbitHiStop();
            const double loStop = camera->orbitLoStop();
            if(!orbit) {
                snprintf(pin_s, sizeof pin_s, "-");
            } else if(camera->orbitPitch >= hiStop - 1e-6) {
                snprintf(pin_s, sizeof pin_s, "hi");
            } else if(camera->orbitPitch <= loStop + 1e-6) {
                snprintf(pin_s, sizeof pin_s, "lo");
            } else {
                snprintf(pin_s, sizeof pin_s, "-");
            }
            printf("[camlog] t=%.3fs mode=%s focus=\"%s\" "
                   "yaw=%+.5f rad pitch=%+.5f rad dist=%.3f m "
                   "fwd=[%+.4f %+.4f %+.4f] up=[%+.4f %+.4f %+.4f] "
                   "lv=[%s] roll=%s pole=%s spin=%s lon=%s ax1=%s gf=%s camh=%s "
                   "hi=%+.5f rad lo=%+.5f rad "
                   "pan=%s aim=%s pin=%s rmb=%d mmb=%d cap=%d fov=%.1f\n",
                   g.time, mode, g.focusTargets[g.focusBody].name,
                   camera->orbitYaw, camera->orbitPitch, camera->distance,
                   camera->forward.x, camera->forward.y, camera->forward.z,
                   camera->up.x, camera->up.y, camera->up.z,
                   lv_s, roll_s, pole_s, spin_s, lon_s, ax1_s, gf_s, camh_s, hiStop, loStop,
                   pan_s, aim_s, pin_s,
                   g.rmbCam ? 1 : 0,
                   g.mmbCam ? 1 : 0,
                   ImGui::GetIO().WantCaptureMouse ? 1 : 0,
                   glm::degrees(camera->fov));
            fflush(stdout);
        }
    }
}

/* The orbital-plane overlay (Settings "Orbital plane"): a ring in the ship's
   orbital plane, a ring in the orbit map's reference plane (Game::map.plane, so
   the dihedral here is the Inc the map and HUD print), and a tick at each point
   where the two cross -- the node line, where a plane change is cheapest (both
   nodes get the same white: for a symmetric plane change either is fine). Like
   the reference circles these are CAMERA-CENTRED: the view's translation is
   dropped, so each plane shows as its horizon line and the rings fix
   orientation only, not where the plane sits relative to the ground. The caller
   binds g.lineshader and passes proj * dmat3(view). */
static void drawOrbitPlane(Game &g, const glm::dmat4 &VP) {
    Vehicle *ship = g.ship;
    /* The orbit state and the stored reference plane both live in the focus
       body's INERTIAL frame; the render frame may be the body's ROTATING one, in
       which case the rings turn with the ground -- which is the point when
       flying. Assert that pairing, not just non-nullness: a mismatch skews the
       rings silently. */
    assert(ship->m_parent != nullptr && ship->m_parent->frame != nullptr
           && ship->m_parent->frame == ship->frame->getNonRotFrame());
    Frame *inertial = ship->m_parent->frame;
    const OrbitElements &o = g.hud.view.o;
    const glm::dvec3 &h_hat = o.h_hat;
    if(glm::dot(h_hat, h_hat) < 0.5) { return; }   // radial / degenerate state
    /* A ship resting on the ground has no conic to take a plane from: its h_hat
       is the circle the ground draws under it, so the ring would be the equator
       wearing an orbit's name. FLYING is not the same case -- a suborbital arc
       has a real plane, and refusing it here left the Map plane combo looking
       dead exactly when a plane change is on the table. */
    if(ship->isGrounded()) { return; }
    const glm::dmat3 to_inertial = ship->frame->GetOrientRelTo(inertial);
    const glm::dvec3 n_orb = glm::transpose(to_inertial) * h_hat;
    const glm::dvec3 n_ref = glm::transpose(to_inertial) * g.hud.view.ref_plane.n_hat;
    // Same convention as orbitPlaneAngles: n_ref x h_hat is the ASCENDING node.
    const glm::dvec3 node = glm::cross(n_ref, n_orb);
    /* Coplanar -- map.plane == kRefOrbit (the reference IS the orbit plane), a
       genuinely equatorial orbit, or an escape the other way round -- means one
       ring and no node to point at. Reuse the HUD's own gate rather than a
       second threshold: rotation preserves |node|, so the ticks and the LAN dash
       can never disagree. */
    const bool coplanar = !g.hud.view.plane.node_ok;
    glm::dvec3 u, v;
    planeTangentBasis(n_orb, coplanar ? glm::dvec3(0.0) : node, u, v);
    // The ring mesh is the XY circle, so the basis columns map +X -> u, +Y -> v,
    // +Z -> the plane normal.
    g.lineshader->setUniform_mat4(0, VP * glm::dmat4(glm::dmat3(u, v, n_orb)));
    g.lineshader->setUniform_vec4(1, glm::vec4(0.0f, 1.0f, 1.0f, 0.5f));  // orbit: cyan
    g.ref_circle_xy->Draw(GL_LINE_LOOP);
    if(!coplanar) {
        // Pin both bases to the node line: each ring then has a vertex on the
        // crossings, and the ticks sit at the ring's +/-X -- the same u for both
        // planes, so one marker mesh serves either basis.
        planeTangentBasis(n_ref, node, u, v);
        g.lineshader->setUniform_mat4(0, VP * glm::dmat4(glm::dmat3(u, v, n_ref)));
        g.lineshader->setUniform_vec4(1, glm::vec4(1.0f, 1.0f, 0.0f, 0.5f));  // reference: yellow
        g.ref_circle_xy->Draw(GL_LINE_LOOP);
        // The basis is pinned to the node line, so the +X tick is the ascending
        // side: the same green/red pair the orbit map's markers use, from the
        // same constants (constants.h), with this overlay's translucent alpha.
        g.lineshader->setUniform_vec4(1, glm::vec4(kNodeAnRgb[0], kNodeAnRgb[1],
                                                   kNodeAnRgb[2], 0.8f));
        g.ref_node_an->Draw(GL_LINES);
        g.lineshader->setUniform_vec4(1, glm::vec4(kNodeDnRgb[0], kNodeDnRgb[1],
                                                   kNodeDnRgb[2], 0.8f));
        g.ref_node_dn->Draw(GL_LINES);
    }
    /* --plane-log: the two normals as this frame drew them, in the RENDER frame.
       inc is rotation-invariant, so it must equal the [orbitlog] inc measured in
       the inertial frame; the components only match [mapdump]'s when the render
       frame IS the inertial one. In the ROTATING frame they must instead match
       the body's own axes: the equator's normal is exactly +Y there. */
    if(g.args.plane_log) {
        const Uint32 now_ms = g.logClockMs();
        if(g.logDue(kGatePlane, now_ms, g.orbit_log_interval_ms)) {
            const double inc = acosUnit(glm::dot(n_orb, n_ref));
            /* The vectors the flight markers were placed FROM, in the render frame,
               so a marker that drifts off the plane it belongs on is visible here
               rather than only on screen: prg -- the conic's velocity turned into this
               frame -- must lie IN the ring's plane, which is the #204/#205 bug class
               (a marker built from the frame-relative velocity sits off it). nrm is
               printed because it is what the +/- pair points at; since #870 it is
               n_orb's own lift rather than a recomputed cross(pos, marker_vel), so the
               two agree by construction and what this row can still catch is a lift
               that disagrees, not a normal derived twice. A dash is the same absence
               the player sees: no conic speed to point along, no plane. */
            char prg_s[64], nrm_s[64], rdl_s[64];
            const int prg_n = g.hud.view.prograde_ok
                ? snprintf(prg_s, sizeof prg_s, "(%.6f,%.6f,%.6f)",
                           g.hud.view.vel_dir.x, g.hud.view.vel_dir.y,
                           g.hud.view.vel_dir.z)
                : snprintf(prg_s, sizeof prg_s, "-");
            const int nrm_n = g.hud.view.normal_ok
                ? snprintf(nrm_s, sizeof nrm_s, "(%.6f,%.6f,%.6f)",
                           g.hud.view.marker_h_hat.x, g.hud.view.marker_h_hat.y,
                           g.hud.view.marker_h_hat.z)
                : snprintf(nrm_s, sizeof nrm_s, "-");
            /* rdl is the +/- radial pair's direction, printed unconditionally because it
               is the one of the three that always has an answer: the line from the focus
               body to the hull needs no speed or plane to exist (game.h). In a bubble
               frame it is also the only one that shows the LIFT being done at all -- pos
               there is the hull's offset from the DECK, and what that points at depends on
               where the building parked it, not on where the planet is. */
            const int rdl_n = snprintf(rdl_s, sizeof rdl_s, "(%.6f,%.6f,%.6f)",
                                       g.hud.view.marker_radial_hat.x,
                                       g.hud.view.marker_radial_hat.y,
                                       g.hud.view.marker_radial_hat.z);
            assert(prg_n > 0 && prg_n < (int)sizeof prg_s);
            assert(nrm_n > 0 && nrm_n < (int)sizeof nrm_s);
            assert(rdl_n > 0 && rdl_n < (int)sizeof rdl_s);
            printf("[planelog] t=%.1fs frame=%s plane=%s inc=%.4f deg "
                   "n_orb=(%.6f,%.6f,%.6f) n_ref=(%.6f,%.6f,%.6f) "
                   "node=(%.6f,%.6f,%.6f) ticks=%s "
                   "prg=%s nrm=%s rdl=%s\n",
                   g.time, ship->frame->building ? "bubble"
                         : (ship->frame->isRotFrame() ? "rot" : "inertial"),
                   refPlaneName(g.hud.view.ref_plane.mode), inc * 180.0 / std::numbers::pi,
                   n_orb.x, n_orb.y, n_orb.z, n_ref.x, n_ref.y, n_ref.z,
                   node.x, node.y, node.z, coplanar ? "-" : "drawn",
                   prg_s, nrm_s, rdl_s);
            fflush(stdout);
        }
    }
}

/* Additive plume strip (engine_plume mesh + texture): every plume pass --
   engine, per-nozzle RCS, the EVA COM puff -- shares this state dance:
   partsshader with its authoring uniforms pinned, additive blend, no depth
   writes, no culling (the strip is a one-sided quad). */
static void drawPlumeQuad(Game &g, const glm::dmat4 &Model, const glm::dmat4 &View,
                          const glm::mat4 &Projection) {
    glm::mat4 ModelViewFloat = View * Model;
    g.partsshader->Bind();
    g.partsshader->setUniform_mat4(0, Projection * ModelViewFloat);
    g.partsshader->setUniform_mat4(1, glm::mat4(1.0)); // identity (GLM 1.0.0+: default ctor is zero)
    g.partsshader->setUniform_vec3(2, glm::vec3(1, 1, 1));
    // Pin the shadow/alpha/tint/flat uniforms rather than inherit the
    // last part draw's values.
    g.partsshader->setUniform_vec1(3, 1.0f);
    g.partsshader->setUniform_vec1(4, 1.0f);
    g.partsshader->setUniform_vec3(5, glm::vec3(1, 1, 1));
    g.partsshader->setUniform_vec1(6, 0.0f);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, g.engine_plume_texture->id);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    // Additive and translucent: no depth writes, like every other
    // translucent pass here.
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    g.engine_plume_mesh->Draw();
    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glBindTexture(GL_TEXTURE_2D, 0);
}

/* One gizmo axis. g.cam_gizmo_seg runs 0 -> +X, so the model matrix pins +X
   onto dir and scales it by len; the other two columns only keep the basis
   rigid -- the segment never reads them. */
static void drawGizmoAxis(Game &g, const glm::dmat4 &VP, const glm::dvec3 &from,
                          const glm::dvec3 &dir, double len, glm::vec4 col) {
    const double l2 = glm::length2(dir);
    if(l2 < 1e-12) { return; }
    const glm::dvec3 d = dir / std::sqrt(l2);
    // Any unit vector off d to build the filler columns from; the parallel one
    // would cross to zero.
    const glm::dvec3 seed = (std::fabs(d.x) < 0.9)
        ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
    const glm::dvec3 a = glm::normalize(seed - d * glm::dot(seed, d));
    const glm::dmat4 model = glm::translate(from)
                           * glm::dmat4(glm::dmat3(d * len, a, glm::cross(d, a)));
    g.lineshader->setUniform_mat4(0, VP * model);
    g.lineshader->setUniform_vec4(1, col);
    g.cam_gizmo_seg->Draw(GL_LINES);
}

/* --cam-gizmo: the frames the orbit camera is built from, painted where the
   player can see them (#876). That issue's complaints are orientation, not
   numbers: a yaw axis lying on the horizon, and a left/right drag that is
   really a roll of the whole image, stay invisible in --cam-log until you
   already know which dot() to look at. Every axis hangs off the focus, because
   the camera IS the viewpoint and paints nothing there.
     red    ref X -- where yaw 0 puts the camera
     green  ref Y
     blue   ref Z both ways -- the yaw axis, i.e. the turntable's pole
     white  the camera's up (screen up, planted at the focus)
     yellow the local vertical at the ship
   Blue along yellow: a left/right drag sweeps the horizon. Blue across it: the
   same drag rolls the picture. --cam-log's pole= prints that angle as a digit,
   for the ref BEFORE the wobble; the gizmo shows the frame this one drew.
   The live ref, wobble included. */
static void drawCamGizmo(Game &g) {
    Camera *camera = g.camera;
    // Ship-relative, like every other draw site: the float cast quantizes on
    // this grid rather than on planet-scale numbers (Camera::renderOrigin).
    const glm::dvec3 from = camera->focusPoint - camera->GetRenderOrigin();
    // Readable at any zoom, short enough to stay near the hull.
    const double len = 0.5 * std::max(
        glm::length(camera->GetPos() - camera->focusPoint), 5.0);
    // Unlike the reference rings, this overlay keeps the view's translation:
    // these lines live at a place in the world, not around the eye.
    const glm::dmat4 VP = glm::dmat4(camera->GetProjection()) * camera->GetView();
    if(camera->mode == CAM_ORBIT) {
        // ref only in orbit mode: free and first person never re-set it, so
        // there it would draw the last orbit frame's basis and call it now.
        const glm::dmat3 r = camera->ref;
        drawGizmoAxis(g, VP, from, r[0], len, glm::vec4(1.0f, 0.0f, 0.0f, 0.8f));
        drawGizmoAxis(g, VP, from, r[1], len, glm::vec4(0.0f, 1.0f, 0.0f, 0.8f));
        drawGizmoAxis(g, VP, from, r[2], len, glm::vec4(0.0f, 0.5f, 1.0f, 0.9f));
        drawGizmoAxis(g, VP, from, -r[2], len, glm::vec4(0.0f, 0.25f, 0.5f, 0.6f));
    }
    drawGizmoAxis(g, VP, from, camera->up, len, glm::vec4(1.0f, 1.0f, 1.0f, 0.8f));
    glm::dvec3 lv;
    if(focusLocalVertical(g, lv)) {
        drawGizmoAxis(g, VP, from, lv, len, glm::vec4(1.0f, 1.0f, 0.0f, 0.9f));
    }
}

/* #1146: the docking approach ladder. A hull whose docking intent names a port gets squares
   normal out of that port's presented face, oriented with the port, so the line to fly and
   the angle of the mouth live in the world instead of only as numbers in the Docking window.
     The rungs are a fixed WORLD size, which is the whole point and the opposite of every
   other HUD mark: the billboards below stand 10 m from the eye and hold their SCREEN size
   (#1145), so a ladder drawn that way would show ten identical squares however far off they
   were and say nothing about distance. Here the shrinkage IS the reading. The cost is the
   flip side of the same arithmetic: at the shipped camera (935 px/rad at 1080p) a 2 m rung is
   0.0047 px at 400 km, so this is the last-20-m tool and the target mark stays the one for
   orbital range. Nothing here culls on that yet -- #1168.
     Depth is left ON: the caller is the opaque world pass, not the depth-off marker block
   that follows, so a rung behind the target is hidden BY the target instead of reading as a
   hatch through the station's own hull. Like every other world draw site this works on
   render-grid numbers (-renderOrigin, so the float cast quantizes on ship-relative values).
     The gate is ASKED, not re-derived. dockSituation() is the verdict the Docking window
   prints and Game::updateDocking acts on, so the world cannot hold up a 20 m "come in this
   way" guide for a mate the gate has refused for a named reason -- target still on the rails,
   the two hulls in different frames, no armed port -- while the window says so beside it. That
   is also what makes the geometry cheap: a pair the gate will not mate is skipped, so every
   drawn pair is same-frame and there is no frame lift to get wrong or to test, and the datum
   for "which rung am I level with" is always the armed port instead of slipping to the COM
   (metres of jump) when a stage press drops it.
     The refusals that DO draw are the geometric ones -- misaligned, too wide, too fast, the
   mass door -- because those are exactly what the ladder is there to help a pilot fix. That
   split is Vehicle::dockGuideWanted(), a column of the same table that says the verdict out
   loud, and tests/test_dock.cpp pins which verdicts are in it. */
static void drawDockLadder(Game &g) {
    Vehicle *ship = g.ship;
    const Vehicle::DockSit s = ship->dockSituation();
    if(!Vehicle::dockGuideWanted(s.why)) {
        /* #873's lesson: say why nothing is drawn, in the same word the window uses, rather
           than letting "stopped" look like "never ran". */
        if(g.args.dockhud_log
           && g.logDue(kGateDockHud, g.logClockMs(), g.orbit_log_interval_ms)) {
            printf("[dockhud] t=%.1fs drawn=0 why=%s\n", g.time,
                   Vehicle::dockWhyToken(s.why));
            fflush(stdout);
        }
        return;
    }
    /* arm/target non-null and same-frame: dockSituation() just certified it, including that
       the target still carries this port, so no belt of my own here -- a scan that
       dereferenced a freed Part would have been the illusion of one, not the thing.
         The distance the ladder speaks in is measured FACE to FACE, the same two faces the
       capture gate measures, not port-centre to port-centre and not to the hull's COM (which
       used to make this column jump metres when a stage press dropped the armed port, and
       meant a different number for where you bolted the port). So faceout below IS [dock]'s
       d= for an on-axis pair, and the highlighted rung is the one at that gap. */
    const glm::dvec3 targetPos = s.b->partPos(s.target);
    const glm::dvec3 armFace = Vehicle::dockFace(
        s.arm, ship->partPos(s.arm), ship->partRot(s.arm), targetPos).face;
    const Vehicle::DockLadder lad = s.b->dockLadder(s.target, armFace);
    assert(lad.valid);
    Camera *camera = g.camera;
    const glm::dvec3 org = lad.face - camera->GetRenderOrigin();
    const double faceout = glm::dot(armFace - lad.face, lad.axis);
    const int nearRung = Vehicle::dockRungAt(faceout);
    glLineWidth(2.0f);
    g.lineshader->Bind();
    const glm::dmat4 VP = glm::dmat4(camera->GetProjection()) * camera->GetView();
    const GLboolean hadBlend = glIsEnabled(GL_BLEND);
    GLboolean hadDepthWrite = GL_FALSE;
    glGetBooleanv(GL_DEPTH_WRITEMASK, &hadDepthWrite);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    /* Every other blended draw in this pass stops writing depth -- atmosphere, billboards,
       the gizmo. Ten translucent rungs punching 1-2 px into the depth buffer is a trap for
       whatever gets drawn after here, and the call site gives no hint of it (#1349). The
       depth TEST stays on: a rung hidden behind the hull is a rung you are not level with. */
    glDepthMask(GL_FALSE);
    const double s2 = Vehicle::kDockRungEdge;
    for(int i = 1; i <= Vehicle::kDockRungCount; i++) {
        const glm::dvec3 c = org + lad.axis * (Vehicle::kDockRungStep * i);
        g.lineshader->setUniform_mat4(0,
            VP * glm::translate(c) * glm::dmat4(glm::dmat3(lad.ru * s2, lad.rv * s2, lad.axis)));
        g.lineshader->setUniform_vec4(1, (i == nearRung)
            ? glm::vec4(1.0f, 1.0f, 1.0f, 0.9f)      // the rung you are level with
            : glm::vec4(0.25f, 0.9f, 1.0f, 0.45f));  // cyan, like the plane overlay
        g.ladder_sq->Draw(GL_LINE_LOOP);
    }
    if(!hadBlend) { glDisable(GL_BLEND); }   // leave the world pass's state as we found it
    glDepthMask(hadDepthWrite ? GL_TRUE : GL_FALSE);
    glLineWidth(1.0f);   // global state: the next GL_LINES drawer inherits it
    if(g.args.dockhud_log
       && g.logDue(kGateDockHud, g.logClockMs(), g.orbit_log_interval_ms)) {
        /* What the rungs were PLACED by. face/axis are in the active ship's frame, which the
           gate has just confirmed the target shares (as [tgtmark]'s com= is that frame's);
           axis is a unit vector a case can hold against the port's own bore. faceout is the
           gap between the two PRESENTED faces measured along the target's bore -- the same
           quantity [dock] calls d= for an on-axis pair, signed, and NOT a camera range. near
           is dockRungAt(faceout): 0 means "level with no rung", either behind the face or
           past the 20 m the ladder reaches. why= is the gate's own verdict, so a row can be
           read beside [dockwin]'s.
           drawn= is this function's decision, not a GPU receipt: deleting the Draw loop leaves
           the row byte-identical -- the closest stdout gets is [perf]'s draws= column. Paint
           pass only, like --relvel-log: --no-paint prints nothing at all. */
        printf("[dockhud] t=%.1fs target=\"%s\" port=%s why=%s rungs=%d edge=%.2f m "
               "step=%.2f m face=[%.3f %.3f %.3f] m axis=[%.4f %.4f %.4f] "
               "faceout=%.3f m near=%d drawn=1\n",
               g.time, s.b->displayName().c_str(), s.target->def->name.c_str(),
               Vehicle::dockWhyToken(s.why),
               Vehicle::kDockRungCount, Vehicle::kDockRungEdge,
               Vehicle::kDockRungStep, lad.face.x, lad.face.y, lad.face.z,
               lad.axis.x, lad.axis.y, lad.axis.z, faceout, nearRung);
        fflush(stdout);
    }
}

/* The card's distance along the deck, as [gatehud] says it. Dashed when the row never got a
   measurement (no target, another world) rather than reading 0 and looking like a hull sat on
   the threshold. Printed on BOTH arms of the row so a case can pin where the ladder switches
   on: the refusal says "out of reach" without saying how far out, and the reach is a property
   of the strip (its authored deck height) as much as of the hull. */
static std::string alongText(const hsi::Read &r) {
    if(r.why != hsi::Read::Measured) return "-";
    char buf[32];
    snprintf(buf, sizeof buf, "%.1f m", r.along);
    return buf;
}

/* #1345: approach gates. The docking ladder's ten squares at the scale an aircraft covers in
   seconds, laid along a runway's 3 deg funnel so the line to fly is somewhere in the world
   rather than only a needle on the HSI card.
     As with the docking ladder, the ladder is ASKED, not re-derived: hsi::approach() is the
   one call that turns the TARGET window's ground row into a Runway, the hull's state in the
   strip's own spin frame, and the verdict the card prints. A painter that rebuilt any of
   those -- picking the deck's end, an air platform's wind drift, the hull's frame -- would
   lay gates at a different airfield from the one the card is reading, and both would look
   equally sure. So the gates refuse exactly when the glidescope bar does: past the tangent
   plane's reach (#1341) there is no 3 deg line to lay anything along, and drawing one beside
   a struck-out bar is the illusion this file keeps having to un-draw.
     The step grows with the range (hsi::gateStep) because ten squares that are 20 m across on
   short final are 400 m across for a hull 10 km out; the ladder changes rung in visible jumps
   rather than resizing every frame, which is what makes it readable as a ruler at all. */
static void drawApproachGates(Game &g) {
    const hsi::Approach a = hsi::approach(g.ship, g.hsiSite(), g.time);
    const bool logDue = g.args.gatehud_log
                     && g.logDue(kGateGateHud, g.logClockMs(), g.orbit_log_interval_ms);
    if(!a.gates.valid) {
        /* #873's lesson: say why nothing is drawn, in the words the card already uses, rather
           than letting "stopped" look like "never ran". funnel= is the card's own column
           (hsi::funnelToken), so this row and an [hsi] row describe the same strip the same
           way: "none" is a pad that authors no funnel, "outofreach" is #1341's refusal, and
           why= says the pairing never got as far as the ruler (no target, another world, an
           orbital building, standing on the deck). end= adds the fourth way the ruler itself
           can stop: with no measurable end there is no threshold to lay gates off (#1287), and
           the row reads why=measured end=abeam gates=0 rather than looking like it never ran. */
        if(logDue) {
            StaticBuilding *site = g.hsiSite();
            printf("[gatehud] t=%.1fs site=\"%s\" why=%s funnel=%s end=%s gates=0 along=%s laid=0 drawn=0\n",
                   g.time, site ? site->display_name.c_str() : "",
                   hsi::whyToken(a.read.why), hsi::funnelToken(a.read),
                   hsi::endToken(a.read),
                   alongText(a.read).c_str());
            fflush(stdout);
        }
        return;
    }
    const hsi::GateLadder &L = a.gates;
    Camera *camera = g.camera;
    /* The lift. The Runway, the hull state and therefore the gates are all in the body's
       SPIN frame -- where a surface strip stands still and where measure() did its work --
       and the paint pass works in the render frame, whose origin is the ship's COM. The same
       two lines StaticBuilding::Draw uses for a building's own pose (terrain.cpp), and for
       the same reason: subtracting the render origin before the float32 cast keeps a 600 km
       body-centred number out of a float matrix. */
    const glm::dmat3 O = a.frame->GetOrientRelTo(g.ship->frame);
    const glm::dvec3 off = a.frame->GetPositionRelTo(g.ship->frame)
                         - camera->GetRenderOrigin();
    glLineWidth(2.0f);
    g.lineshader->Bind();
    const glm::dmat4 VP = glm::dmat4(camera->GetProjection()) * camera->GetView();
    const GLboolean hadBlend = glIsEnabled(GL_BLEND);
    GLboolean hadDepthWrite = GL_FALSE;
    glGetBooleanv(GL_DEPTH_WRITEMASK, &hadDepthWrite);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);   // as drawDockLadder above: test on, write off (#1349)
    const glm::dvec3 base = off + O * L.base;
    const glm::dvec3 du = O * L.ru, dv = O * L.rv, dd = O * L.dir;
    int laid = 0;
    for(int n = 1; n <= L.count; n++) {
        /* The same 1 m square the docking ladder draws, scaled to the gate rather than to a
           rung: wide by tall, since an airframe is wider than it is tall. The count, not the
           rung's ten: gateLadder() stops the ladder where the plane stops answering, so the
           squares never stand on ground the card beside them refuses (#1341). */
        const glm::dvec3 c = base + dd * (L.step * n);
        g.lineshader->setUniform_mat4(0,
            VP * glm::translate(c) * glm::dmat4(glm::dmat3(du * L.wide, dv * L.tall, dd)));
        g.lineshader->setUniform_vec4(1, (n == L.nearGate)
            ? glm::vec4(1.0f, 1.0f, 1.0f, 0.9f)      // the gate you are level with
            : glm::vec4(0.45f, 0.85f, 0.55f, 0.4f)); // green, so it reads as ground equipment
        g.ladder_sq->Draw(GL_LINE_LOOP);
        laid++;
    }
    if(!hadBlend) { glDisable(GL_BLEND); }   // leave the world pass's state as we found it
    glDepthMask(hadDepthWrite ? GL_TRUE : GL_FALSE);
    glLineWidth(1.0f);   // global state: the next GL_LINES drawer inherits it
    if(logDue) {
        /* What the gates were PLACED by. base/dir are in the RENDER frame (ship-relative,
           like [dockhud]'s face=), because that is the frame the draw call was handed; ru/rv
           are unit and folded into the model matrix instead of printed. out is the hull's
           distance down the funnel measured ON the ladder -- the figure the step and the lit
           gate come from -- which is not the card's along= (that is measured along the deck)
           and not a camera range. gates= is how many were LAID, which is the rung's ten cut
           short wherever the plane stopped answering; near=0 means "level with no gate",
           inside half a step of the threshold or past that cut.
           laid= counts the Draw calls this function actually made. That is not redundant
           with gates=: it is the one way stdout can see the LOOP bound, so a painter that
           walked the rung's ten instead of the cut count reddens a CHECK instead of logging
           four and drawing ten (verified by mutation -- without this column that mutant walks
           all four gate cases green: 1345-a/b/c, and 1346-a, which sits inside the reach).
           drawn= is this function's decision, not a GPU receipt: the closest stdout gets to
           the pixels is [perf]'s draws= column. Paint pass only, like --dockhud-log. */
        StaticBuilding *site = g.hsiSite();
        const double out = glm::dot(a.hullPos - L.base, L.dir);
        printf("[gatehud] t=%.1fs site=\"%s\" why=%s funnel=%s end=%s gates=%d along=%s step=%.1f m "
               "wide=%.1f m tall=%.1f m base=[%.3f %.3f %.3f] m dir=[%.4f %.4f %.4f] "
               "out=%.1f m near=%d laid=%d drawn=1\n",
               g.time, site ? site->display_name.c_str() : "",
               hsi::whyToken(a.read.why), hsi::funnelToken(a.read),
               hsi::endToken(a.read),   // "chosen" on every laid row: gateLadder() refuses else (#1287)
               L.count, alongText(a.read).c_str(), L.step, L.wide, L.tall,
               base.x, base.y, base.z, dd.x, dd.y, dd.z, out, L.nearGate, laid);
        fflush(stdout);
    }
}

/* Paint half of the 3D pass (#212). The postfx Begin/End pair lives in main.cpp
   around the clear and this call: no path leaves an FBO bound with no blit. */
void paintWorld(Game &g) {
    TransferPlanner &planner = g.xferPlanner;
    Vehicle *ship = g.ship;
    Frame *rf = ship ? ship->frame : g.home->frame;
    TerrainBody *localBody = ship ? ship->m_parent : g.home;
    const std::vector<TerrainBody *> &planets = g.sys.bodies;
    TerrainBody *sun = g.sun;
    Camera *camera = g.camera;

    ShipView &view = g.hud.view;
    glm::dvec3 &vel = view.vel;
    glm::dvec3 &facing = view.facing;

    const glm::dvec3 com = ship ? ship->get_center_of_mass() : glm::dvec3(0.0);

    // Starfield first as pure background: depth test and write off, one pass
    // regardless of how many bodies the scene has.
    if(g.draw_starfield) {
        glDepthMask(GL_FALSE);
        glDisable(GL_DEPTH_TEST);
        g.skybox->Draw(camera, g.skyboxshader, sun->frame->GetOrientRelTo(rf),
                       skyGain(g, rf, sun, camera, localBody,
                               ship ? com : camera->GetPos()));
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
    }

    if(g.world_drawing == true) {
        // one per home body; StaticBuilding::Draw culls itself off-body
        for(auto *b : planets) {
            for(auto *p : b->pads) {
                p->Draw(camera, localBody, rf);
            }
        }
        // Ships in another frame are transformed into the render frame by
        // Vehicle::Draw. The vehicles are one list; a ship's frame is its own.
        for(auto *s : g.vehicles) {
            s->Draw(camera, rf);
        }
    }

    /* --pose-jitter: is the DRAWN relative pose quantized to the logic tick?
       The ship is pinned at renderOrigin, so the drawn offset is the COM alone
       -- do NOT subtract frame->root_pos: that is universe-root axes, and would
       measure the planet's own orbital motion. Steady gap with a ragged fdt is
       frame PACING, which interpolation cannot fix. Wall time is steady_clock,
       not SDL_GetTicks (1 ms ticks is too coarse for a 60 Hz frame). */
    if(g.args.pose_jitter && ship && localBody && localBody->frame) {
        const auto now = std::chrono::steady_clock::now();
        /* Re-arm on any discontinuity, or its jump reads as a jitter spike: a
           different ship, a Frame handoff, or a gap over a few frames. */
        const bool stale =
            !g.pose_jitter_armed
            || g.pose_jitter_prev_ship != ship
            || g.pose_jitter_prev_frame != ship->frame
            || std::chrono::duration<double>(
                   now - g.pose_jitter_prev_t).count() > 0.25;
        if(!stale) {
            const double fdt = std::chrono::duration<double>(
                now - g.pose_jitter_prev_t).count();
            const double gap = glm::length(com - g.pose_jitter_prev);
            // Attitude steps the same way, and the orbit basis comes from the
            // ship's axes, so a stepped attitude rotates the whole image.
            double dang = -1.0;
            if(ship->attitudeRef() != nullptr) {
                dang = glm::angle(ship->attitudeBasis()[2], g.pose_jitter_prev_nose);
            }
            printf("[jitter] t=%9.3f fdt=%6.2f ticks=%2d alpha=%.3f "
                   "r=%12.1f gap=%10.4f dang=%9.6f\n",
                   g.time, 1000.0 * fdt, (int)g.logic_ticks, g.accumulator / g.dt,
                   glm::length(com), gap, dang);
            fflush(stdout);
        }
        g.pose_jitter_prev = com;
        if(ship->attitudeRef() != nullptr) {
            g.pose_jitter_prev_nose = ship->attitudeBasis()[2];
        }
        g.pose_jitter_prev_ship = ship;
        g.pose_jitter_prev_frame = ship->frame;
        g.pose_jitter_prev_t = now;
        g.pose_jitter_armed = true;
    }

    if(g.world_drawing == true) {
        for(auto&& planet : planets) {
            planet->Draw(camera, sun, rf, !g.args.no_skirt);
        }
    }

    // Transparent shells over the opaque bodies, depth-write off; cloud decks
    // draw first (under the rim).
    if(g.world_drawing == true) {
        for(auto&& planet : planets) {
            if(!g.args.no_ocean) {
                planet->DrawOcean(camera, sun, rf, g.time);
            }
            if(!g.args.no_clouds) {
                planet->DrawClouds(camera, sun, rf, g.time);
            }
            if(!g.args.no_atmosphere) {
                planet->DrawAtmosphere(camera, sun, rf);
            }
            /* Rings last: the depth test is what hides the far arc behind the
               planet. That test is real now -- the scene target's float depth
               separates a planet from its ring at any range (#263). */
            if(!g.args.no_rings) {
                planet->DrawRings(camera, sun, rf);
            }
        }
    }

    /* The orbital-plane overlay and the reference circles (Settings "Orbital
       plane" / "Reference circles"). Both drop the view's TRANSLATION, so every
       ring is centred on the camera: they read as orientation rings around the
       viewpoint rather than lines painted at a fixed place in the world.
       --plane-log reports what the orbital-plane overlay draws, so asking for the
       log draws it: the overlay is otherwise a settings checkbox and the flag
       would print nothing.

       They are drawn HERE -- after the bodies and the hulls, before every in-world
       marker, plume and the cam gizmo -- with the depth test live and depth writes
       off (#1180). At the mesh's own radius a ring was the nearest thing on
       screen: 1000 m from the eye against a 600 km planet, so under
       glDepthFunc(GL_GEQUAL) the line painted straight across the world. Because
       the rings are camera-centred their radius is PURE depth -- a point and its
       multiple project to the same pixel -- so scaling the mesh about the eye
       costs nothing on screen and only decides who wins the test. Push the ring
       past the focus body's far limb and the body wins exactly where it covers the
       line, and the hull wins wherever it covers it (the camera sits a chase
       distance off the hull, so that was already true). The transparent shells
       above never write depth, so the only depths in play are terrain, bodies and
       hulls; with depth writes off the rings hide nothing either, and they still
       paint over the starfield, which writes none. */
    if(g.draw_ref_circles || g.draw_orbit_plane || g.args.plane_log) {
        glLineWidth(4);
        g.lineshader->Bind();
        /* 2x the far limb (eye to centre plus the body's radius): past it, every
           direction the body covers is a direction the body wins. Uniform scale,
           so the node ticks ride with the rings. */
        const double far = 2.0 * (glm::length(localBody->CameraInBodyFrame(camera))
                                  + localBody->seaLevelRadius());
        const double sc = far / kRingMeshRadiusM;
        const glm::dmat4 VP = glm::dmat4(camera->GetProjection())
                            * glm::dmat4(glm::dmat3(camera->GetView()))
                            * glm::dmat4(glm::dvec4(sc, 0, 0, 0), glm::dvec4(0, sc, 0, 0),
                                         glm::dvec4(0, 0, sc, 0), glm::dvec4(0, 0, 0, 1));
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        if(g.draw_ref_circles) {
            g.lineshader->setUniform_mat4(0, VP);
            // XZ plane (flat / orbital-equatorial reference): green
            g.lineshader->setUniform_vec4(1, glm::vec4(0, 1, 0, 0.5));
            g.ref_circle_xz->Draw(GL_LINE_LOOP);
            // XY plane (vertical / meridian reference): magenta
            g.lineshader->setUniform_vec4(1, glm::vec4(1, 0, 1, 0.5));
            g.ref_circle_xy->Draw(GL_LINE_LOOP);
        }
        if(ship && (g.draw_orbit_plane || g.args.plane_log)) {
            drawOrbitPlane(g, VP);
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        // Restore: the width is global state, and the Bullet debug drawer draws
        // GL_LINES with whatever the last setter left.
        glLineWidth(1.0f);
    }

    /* draw engine plume */
    glm::dmat4 View = camera->GetView();
    glm::mat4 Projection = camera->GetProjection();
    if(ship && ship->m_thrust > 0) {
        for(Part *p : ship->parts) {
            if(!p->isThruster()) { continue; }
            // Air-breathing engines have no rocket plume.
            if(p->isJet()) { continue; }
            /* Only engines armed THIS tick (ApplyThrust): m_thrust is a coarse
               "something fired" flag, so a lit stage would otherwise paint
               plumes on un-ignited higher stages. */
            if(p->armedThrust <= 0.0f) { continue; }
            // The plume mesh is authored for the base part (radius 1 m,
            // height 2 m): scale it to this thruster's size.
            const double radius = p->def->radius;
            const double height = p->def->height;
            /* The part pose is COM-relative: the ACTIVE ship's COM IS the
               renderOrigin, so no huge absolute coord is materialized
               (precision). */
            glm::dvec3 plumePos; glm::dmat3 plumeRot;
            ship->partPoseRelCom(p, plumePos, plumeRot);
            /* TVC: the exhaust leaves along the swung thrust axis, so the
               plume frame rides the part's live gimbal (zero gimbal is
               exactly the authored pose). The pivot is the part's own
               origin -- the mesh already hangs from it. */
            plumeRot = gimbalRot(plumeRot, p->gimbal[0], p->gimbal[1]);
            glm::dmat4 Model = glm::translate(plumePos) * glm::dmat4(plumeRot)
                * glm::dmat4(glm::dmat3(radius, 0.0, 0.0,
                                         0.0, radius, 0.0,
                                         0.0, 0.0, height / 2.0));
            drawPlumeQuad(g, Model, View, Projection);
        }
    }
    /* end draw engine plume */

    /* RCS plumes (#428 follow-up): one per nozzle that fired the last RCS
       substep (Part::rcsFired), hanging off the pod OPPOSITE its force dir --
       the exhaust leaves backwards, exactly like an engine's. */
    if(ship && ship->rcsBurned()) {
        const glm::dvec3 camR = glm::normalize(glm::cross(g.camera->forward, g.camera->up));
        for(Part *p : ship->parts) {
            if(!p->isRcs()) { continue; }
            bool posed = false;
            glm::dvec3 podPos; glm::dmat3 podRot;
            for(size_t ni = 0; ni < p->def->rcsNozzleCount(); ni++) {
                const double N = p->rcsFired[ni];
                if(N <= 1e-6) { continue; }  // NNLS dust is not a visible firing
                if(!posed) { ship->partPoseRelCom(p, podPos, podRot); posed = true; }
                /* The strip extends toward -z, so its z rides the FORCE dir
                   (= -bell dir: rcs_nozzles are exhaust rays, shipdef.h):
                   the flame runs out along the fired bell's own ray. */
                const glm::dvec3 zw = -glm::normalize(podRot * p->def->rcsNozzleDir(ni));
                /* The strip is a one-sided flat quad: seed its width axis
                   from the camera (as the COM puff does) so it never goes
                   edge-on and collapses to a sliver. */
                const glm::dvec3 seed = (std::abs(glm::dot(camR, zw)) < std::abs(glm::dot(g.camera->up, zw)))
                    ? camR : g.camera->up;
                const glm::dvec3 xw = glm::normalize(seed - glm::dot(seed, zw) * zw);
                const glm::dmat3 basis(xw, glm::cross(zw, xw), zw);
                /* engine_plume.obj units: half-width 2, strip spans z -1..-5
                   (length 4, a 1-unit gap from the pivot). Start the strip
                   AT THE BELL'S FACE (part radius out along the ray, then
                   close the mesh's own gap): the flame is 4*sz long, so ~0.8 m at
                   the shipped box's 60 N and ~1.6 m at a 250 N bell. */
                const double sz = 0.025 * std::sqrt(N);
                const double sx = 0.25 * sz;
                glm::dmat4 Model = glm::translate(podPos + zw * (sz - p->def->radius))
                    * glm::dmat4(basis)
                    * glm::dmat4(glm::dmat3(sx, 0.0, 0.0,
                                            0.0, sx, 0.0,
                                            0.0, 0.0, sz));
                drawPlumeQuad(g, Model, View, Projection);
            }
        }
    }
    /* end draw per-nozzle RCS plumes */

    /* Nozzle-less RCS (the EVA suit, eva.cpp) gets the old COM puff: from the
       COM along the armed ship-relative direction. The quad spans the exhaust
       direction and the camera axis LEAST aligned with it, keeping the flat
       strip screen-facing. Ships with pods draw plumes per nozzle, above. */
    if(ship && ship->rcsTranslating()
       && ship->firstRcsPart() == nullptr) {
        const glm::dvec3 z = ship->rcsWorldDir();  // thrust dir; the mesh extends toward -z
        const glm::dvec3 camR = glm::normalize(glm::cross(g.camera->forward, g.camera->up));
        const glm::dvec3 seed = (std::abs(glm::dot(camR, z)) < std::abs(glm::dot(g.camera->up, z)))
            ? camR : g.camera->up;
        const glm::dvec3 x = glm::normalize(seed - glm::dot(seed, z) * z);
        const glm::dvec3 y = glm::cross(z, x);
        /* 2 m wide, 3 m long off the COM; COM == renderOrigin here. */
        const double sx = 0.5, sz = 0.75;
        glm::dmat4 Model = glm::translate(z * sz)
            * glm::dmat4(glm::dmat3(x, y, z))
            * glm::dmat4(glm::dmat3(sx, 0.0, 0.0,
                                         0.0, sx, 0.0,
                                         0.0, 0.0, sz));
        drawPlumeQuad(g, Model, View, Projection);
    }
    /* end draw RCS plume */

    /* #1146: the docking approach ladder, called HERE because this is where depth is still
       on -- the block below turns it off for the billboards, and a ladder painted through
       the target's own hull would read as a hatch, not as a ladder.
       #1345's approach gates go beside it for the same reason: a runway gate seen through a
       hill should be hidden by the hill. */
    if(ship) { drawDockLadder(g); drawApproachGates(g); }

    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // Flight, transfer and docking markers are all ship-relative: drawn only
    // with a ship.
    if(ship) {
    g.front_indicator->pos = facing;
    /* The nose billboard needs no roll of its own: Billboard::Draw aligns the
       quad to the SCREEN basis, not the hull's. Until #876's blend that read as
       "the orbit camera already tracks the ship's roll"; in the ground frame a
       rolled hull now looks rolled and the horizon stays level, which is the
       same alignment seen from the other side. */
    g.front_indicator->Draw(camera, std::numbers::pi);
    /* Prograde and the normal pair are the CONIC's, so they read marker_vel --
       the orbital velocity in this frame. vel is the frame-relative one, which
       inside the rotating surface frame misses the ground's own motion: the
       markers then sit off the plane the orbital-plane overlay draws, and a
       slowly flying ship points nowhere near its orbit's prograde.
       Both pairs are gated on the flags updateShipView sets (#870). A hull resting
       on a world that does not turn, or parked where |omega x r| vanishes, has a
       conic speed of contact-solver residue: the green diamond would then point at a
       random heading and the normal pair at whatever that residue crossed with, and
       glm's normalize of an exactly zero vector is NaN, which Billboard::Draw would
       multiply straight into its model matrix. Absent markers beat random ones -- the
       air pair below does the same with air_dir_valid.
       Radial is the line from the FOCUS BODY to the hull, so it reads marker_radial_hat
       (orbit_pos lifted back into this frame) rather than pos. For a body's inertial or
       rotating frame those two are the same vector; a #850 building bubble's origin is the
       building, and there pos is the hull's offset from the building -- the pair would
       point along the station and hold there while the planet turns (#892). */
    if(view.prograde_ok) {
        g.prograde_indicator->pos = view.marker_vel;
        g.prograde_indicator->Draw(camera, std::numbers::pi);
        g.retrograde_indicator->pos = - view.marker_vel;
        g.retrograde_indicator->Draw(camera, std::numbers::pi);
    }
    if(view.radial_ok) {
        g.radial_in_indicator->pos = - view.marker_radial_hat;
        g.radial_in_indicator->Draw(camera, std::numbers::pi);
        g.radial_out_indicator->pos = view.marker_radial_hat;
        g.radial_out_indicator->Draw(camera, std::numbers::pi);
    }
    if(view.normal_ok) {
        /* The conic's own normal, unit and already lifted into this frame
           (updateShipView), so the flag above describes this very vector -- and this
           pair cannot disagree with the ring the overlay draws beside it. */
        g.normal_plus_indicator->pos = view.marker_h_hat;
        g.normal_plus_indicator->Draw(camera, std::numbers::pi);
        g.normal_minus_indicator->pos = -view.marker_h_hat;
        g.normal_minus_indicator->Draw(camera, std::numbers::pi);
    }
    /* Air-relative prograde/retrograde (#498): the direction the AIR sees the ship
       moving, so the one the aero law -- and a pilot flying in it -- actually
       answers to. Only while there is air and a flow with a direction, so on the
       pad or above the shell the conic pair is all there is. Showing both at once
       is deliberate: the green diamond is where the ORBIT is going and the yellow
       one where the ship is pushing air out of the way, and at aircraft speeds
       those are 16 deg apart on Kerbin. #498's complaint was that only the first
       existed; the fix is to show the second, not to move the first -- the
       orbital-plane overlay and the normal pair are still the conic's (see the
       comment above and #204/#205). */
    if(view.air_dir_valid) {
        g.air_prograde_indicator->pos = view.air_dir;
        g.air_prograde_indicator->Draw(camera, std::numbers::pi);
        g.air_retrograde_indicator->pos = -view.air_dir;
        g.air_retrograde_indicator->Draw(camera, std::numbers::pi);
    }
    // Transfer burn direction (TARGET window, with "Compute transfer" on --
    // xfer.valid is what the planner clears when planning goes off).
    if(planner.xfer.valid && glm::length(planner.xfer.burn_dir) > 0.0) {
        g.burn_indicator->pos = planner.xfer.burn_dir;
        g.burn_indicator->Draw(camera, std::numbers::pi);
    }
    /* The transfer target, resolved and lifted ONCE for this paint frame: the
       relative-velocity pair below reads its inertial velocity, the target mark
       reads its point. Every other marker reads a state the state pass computed
       once (refreshShipState); the transfer target has no such field yet, so the
       least this pass can do is not walk the frame tree per marker group. */
    Frame *tgt_inertial = ship->frame->getNonRotFrame();
    const auto *xt = planner.target();
    const TransferPlanner::TargetState tstate =
        xt != nullptr ? planner.targetState(*xt, tgt_inertial)
                      : TransferPlanner::TargetState{};
    // The target's point in THIS render frame. switchFrameState always produces
    // the velocity too; only the mark's caller has no use for it.
    glm::dvec3 tgt_pt = glm::dvec3(0.0), tgt_vel = glm::dvec3(0.0);
    if(xt != nullptr) {
        switchFrameState(tgt_inertial, ship->frame, tstate.r, tstate.v,
                         tgt_pt, tgt_vel);
    }
    /* Target relative velocity: two markers (you-target / target-you).
       A BODY target gets neither: its relative state is the intercept the
       TARGET window already prints, and there is no direction at a planet worth
       burning against. A vessel or an orbital station (#873) does, and so does
       an armed docking port whether or not it is the transfer target. A GROUND row
       (#1243) does too, and that is much of why a player selects one: the lift
       below takes the pad's own motion out of the rotating frame -- the co-rotation
       for a surface strip, the wind for a platform -- so the pair reads the speed
       OVER the runway rather than that plus the planet turning under it. */
    {
        // Both velocities into the shared inertial frame (stasis + frame
        // velocity), then the difference back into this render frame.
        Frame *inertial = tgt_inertial;
        Frame *sf = ship->frame;
        const char *rel_kind = nullptr;
        const char *rel_name = nullptr;
        glm::dvec3 tv = glm::dvec3(0.0);
        if(xt != nullptr && xt->kind() != TargetKind::body) {
            /* The solver's own lift (TransferPlanner::targetState, resolved once
               above for this frame), so the markers cannot disagree with the plan
               printed for the target -- and a station contributes the velocity its
               own pose law drives (#850), with no COM offset or stasis term to
               get wrong. */
            tv = tstate.v;
            rel_kind = kindName(xt->kind());
            rel_name = xt->name;
        } else if(ship->dockTargetShip != nullptr
                  && ship->dockTargetPort != nullptr) {
            Vehicle *ts = ship->dockTargetShip;
            Frame *tsf = ts->frame;
            const glm::dvec3 tcom = ts->get_center_of_mass();
            const glm::dmat3 Ot = tsf->GetOrientRelTo(inertial);
            tv = Ot * (ts->GetVel() + tsf->GetStasisVelocity(tcom))
               + tsf->GetVelocityRelTo(inertial);
            rel_kind = "dock";
            rel_name = ts->displayName().c_str();
        }
        // A null kind means nothing to mark: a body target, or no target and no
        // armed docking port.
        if(rel_kind != nullptr) {
            const glm::dmat3 Os = sf->GetOrientRelTo(inertial);
            const glm::dvec3 sv = Os * (vel + sf->GetStasisVelocity(com))
                + sf->GetVelocityRelTo(inertial);
            const glm::dvec3 relvel = glm::transpose(Os) * (tv - sv);  // target − you
            if(glm::length(relvel) > 1e-9) {
                // you − target: the prograde (diamond) icon
                g.relvel_indicator->pos = -relvel;
                g.relvel_indicator->Draw(camera, std::numbers::pi);
                // target − you: the retrograde (X) icon
                g.relvel_retro_indicator->pos = relvel;
                g.relvel_retro_indicator->Draw(camera, std::numbers::pi);
            }
            /* --relvel-log: the relative state the two markers are placed from,
               at the --orbit-interval gate -- INCLUDING the samples where the
               markers were skipped (a difference under 1e-9), because "it drew
               nothing" is a fact worth seeing. They are billboards in a 3D pass,
               so nothing else in the log says whether a target reached this code
               at all -- which is exactly how a station target used to fail:
               silently, drawing nothing while the TARGET window planned for it
               (#873). tgt_v is the target's speed in the shared inertial frame, so
               a case can check it against the target's own conic rather than
               trusting the marker. rel_spd, not dv: [xferlog]'s dv_ fields are
               burns, this is a closing speed. Paint pass only, like --plane-log:
               --no-paint prints nothing at all. */
            if(g.args.relvel_log
               && g.logDue(kGateRelVel, g.logClockMs(), g.orbit_log_interval_ms)) {
                printf("[relvel] t=%.1fs target=\"%s\" kind=%s rel_spd=%.4f m/s "
                       "tgt_v=%.4f m/s rel=[%.4f %.4f %.4f]\n",
                       g.time, rel_name, rel_kind, glm::length(relvel),
                       glm::length(tv), relvel.x, relvel.y, relvel.z);
                fflush(stdout);
            }
        }
    }
    /* And the target itself (#1145). The pair above answer "which way do I burn";
       this one answers "which way is the thing I'm going to", so a selected
       target is visible in the world and not only as text in the TARGET window.
       It is drawn the way every other marker is drawn: Draw stands its quad 10 m
       from the eye along whatever vector it is handed, which is what keeps the
       screen size fixed -- pointed AT the target rather than at a burn.
       Deliberately NOT gated on planner.xfer.valid the way the burn marker is:
       the mark answers where the target is, and a target with no solution yet is
       still the target. Depth is off for this whole block, so it shows through a
       world in front of it -- for a body target that is not a courtesy, its
       centre is inside the body by construction. */
    if(xt != nullptr) {
        /* Draw takes a DIRECTION, and a zero-length one normalizes to NaN and
           blanks the quad -- same defence the two markers above run. What is
           reachable is the hull parked at the station it has selected (measured:
           39.9 m inside the target's own bubble, 6.6 m between two hulls on
           pads); the active hull is never one of its own target rows, so "a chase
           cam on the target itself" is not. */
        const glm::dvec3 eye2tgt = tgt_pt - camera->pos;
        const double dist = glm::length(eye2tgt);
        const bool placed = dist > 1e-9;
        if(placed) {
            g.target_indicator->pos = eye2tgt;
            g.target_indicator->Draw(camera, std::numbers::pi);
        }
        /* --tgtmark-log: what the marker was actually GIVEN, at the
           --orbit-interval gate, in this pass's own frame. com is the target's
           point; r_f is that point's distance from the FOCUS body's centre --
           the authored number a case can hold it to (the Kerbin station fixture
           sits 400 km over a 600 km Kerbin, so 1.0e6 m) rather than trusting
           that a mark exists; cam is the eye, which is what lets a case test
           dir against com - cam instead of taking it on faith; dist is eye to
           target, which the marker's screen size is indifferent to by design;
           dir is the normalized vector the billboard itself was handed, read
           back off the marker as [planelog]'s rdl= is, and dashes when the guard
           above skipped the draw. drawn= is that guard's decision, not a GPU
           receipt: deleting the Draw call leaves this row byte-identical, so
           nothing here can prove a GL draw ran -- and it stops proving anything
           else either. Paint pass only, like --relvel-log: --no-paint prints
           nothing at all. */
        if(g.args.tgtmark_log
           && g.logDue(kGateTgtMark, g.logClockMs(), g.orbit_log_interval_ms)) {
            char dirbuf[64];
            if(placed) {
                const glm::dvec3 dn = glm::normalize(g.target_indicator->pos);
                snprintf(dirbuf, sizeof dirbuf, "[%.6f %.6f %.6f]",
                         dn.x, dn.y, dn.z);
            } else {
                snprintf(dirbuf, sizeof dirbuf, "-");
            }
            printf("[tgtmark] t=%.1fs target=\"%s\" kind=%s com=[%.3f %.3f %.3f] m "
                   "r_f=%.1f m cam=[%.3f %.3f %.3f] m dist=%.1f m dir=%s drawn=%d\n",
                   g.time, xt->name, kindName(xt->kind()), tgt_pt.x, tgt_pt.y,
                   tgt_pt.z, glm::length(tstate.r), camera->pos.x, camera->pos.y,
                   camera->pos.z, dist, dirbuf, placed ? 1 : 0);
            fflush(stdout);
        }
    }
    }
    // horizon_indicator->pos = groundHed;
    // horizon_indicator->Draw(camera, std::numbers::pi);

    if(g.args.cam_gizmo) {
        glLineWidth(3);
        g.lineshader->Bind();
        drawCamGizmo(g);
        glLineWidth(1.0f);
    }

    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);

    if(g.physics_debug_drawing == true) {
        glDisable(GL_DEPTH_TEST);
        debug_draw(camera);
        glEnable(GL_DEPTH_TEST);
    }
}

/* The VAB build tree's shroud test: same shared childBelow as
   Vehicle::hasChildBelow (shipdef.h). */
static bool vabChildBelow(const BuildShip &bs, size_t i) {
    const BuildPart &bp = bs.parts[i];
    for(size_t j = 0; j < bs.parts.size(); j++) {
        if(j == i || bs.parts[j].parent != (int)i) { continue; }
        if(childBelow(bp.def->radius, bp.localPos, bp.localRot,
                      bs.parts[j].localPos)) { return true; }
    }
    return false;
}

/* The editor's state half (#212): no LOD -- running it here would build ground
   collision around the build centre. The sim still coasts while you build. */
void refreshVab(Game &g) {
    /* Render frame centred on the build tree; ref = identity so screen-up is
       world +Z. */
    Camera *cam = g.camera;
    cam->renderOrigin = g.vab.center;
    cam->ref = glm::dmat3(1.0);
    // The editor's frame is the build tree, which has no deck to stop at:
    // leaving a flight frame's downLimit here would hold the editor's pitch to
    // wherever the last landed hull's stop was. Same for a backdrop's narrow
    // band (#1301).
    cam->downLimit = Camera::kPitchLimit;
    cam->upLimit = Camera::kPitchLimit;
    cam->Follow(g.vab.center);
    cam->ComputeView();

    const glm::dvec3 com =
        g.ship ? g.ship->get_center_of_mass() : glm::dvec3(0.0);
    refreshShipState(g, com);
}

void paintVab(Game &g) {
    Camera *cam = g.camera;
    glm::vec3 sunlight = glm::normalize(glm::vec3(0.4f, 0.8f, 0.35f));
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        const BuildPart &bp = g.vab.build.parts[i];
        if(bp.def == nullptr) { continue; }
        Mesh *m = get_mesh(std::string("res/") + bp.def->mesh);
        Texture *t = get_texture(std::string("res/") + bp.def->texture);
        if(m == nullptr || t == nullptr) { continue; }
        const glm::dmat4 model = glm::translate(bp.localPos)
                               * glm::dmat4(bp.localRot);
        DrawOpts opts;
        opts.flat = 0.8f;   // mostly studio light, a touch of bias (the editor look)
        if((int)i == g.vab.selected) { opts.tint = glm::vec3(1.0f, 0.75f, 0.2f); }
        /* The 3D hover and a staging-ladder row point at the same thing: "this part". The
           row has no id to read, so the ship answers instead (#1022). */
        else if((int)i == g.vab.hover || (int)i == g.vab.listHover) {
            opts.tint = glm::vec3(0.6f, 1.0f, 0.6f);
        }
        DrawModelAt(cam, m, g.partsshader, t, model, sunlight, 1.0f,
                    glm::dmat4(1.0), opts);

        /* Engine shroud (PartDef.shroud): a part attached on the exhaust face
           hides the engine. */
        if(!bp.def->shroud.empty() && vabChildBelow(g.vab.build, i)) {
            Mesh *sm = get_mesh(std::string("res/") + bp.def->shroud);
            Texture *st = get_texture(std::string("res/") + bp.def->shroud_texture);
            if(sm != nullptr && st != nullptr) {
                DrawModelAt(cam, sm, g.partsshader, st, model, sunlight,
                            1.0f, glm::dmat4(1.0), opts);
            }
        }
    }

    // The armed part's (or subassembly's) ghost at the hovered attach target.
    if(g.vab.ghostValid) {
        DrawOpts go;
        go.alpha = 0.4f;
        go.flat = 0.8f;   // the ghosts share the editor's lighting
        if(g.vab.ghostAssembly >= 0
           && (size_t)g.vab.ghostAssembly < g.vab.subassemblies.size()) {
            /* The whole tree rides each solved root pose: the primary plus each
               symmetry clone. */
            const BuildShip &sub = g.vab.subassemblies[(size_t)g.vab.ghostAssembly].ship;
            for(size_t pass = 0; pass < 1 + g.vab.ghostClones.size(); pass++) {
                const glm::dvec3 rp = (pass == 0)
                    ? g.vab.ghostPos : g.vab.ghostClones[pass - 1].pose.childPos;
                const glm::dmat3 rr = (pass == 0)
                    ? g.vab.ghostRot : g.vab.ghostClones[pass - 1].pose.childRot;
                for(size_t i = 0; i < sub.parts.size(); i++) {
                    const BuildPart &bp = sub.parts[i];
                    if(bp.def == nullptr) { continue; }
                    Mesh *m = get_mesh(std::string("res/") + bp.def->mesh);
                    Texture *t = get_texture(std::string("res/") + bp.def->texture);
                    if(m == nullptr || t == nullptr) { continue; }
                    const glm::dmat4 model =
                        glm::translate(rp + rr * bp.localPos)
                        * glm::dmat4(rr * bp.localRot);
                    DrawModelAt(cam, m, g.partsshader, t, model, sunlight, 1.0f,
                                glm::dmat4(1.0), go);
                }
            }
        } else if(!g.vab.armed.empty()) {
            const PartDef *ad = g.parts.find(g.vab.armed);
            if(ad != nullptr) {
                Mesh *gm = get_mesh(std::string("res/") + ad->mesh);
                Texture *gt = get_texture(std::string("res/") + ad->texture);
                if(gm != nullptr && gt != nullptr) {
                    const glm::dmat4 gmodel = glm::translate(g.vab.ghostPos)
                                            * glm::dmat4(g.vab.ghostRot);
                    DrawModelAt(cam, gm, g.partsshader, gt, gmodel, sunlight,
                                1.0f, glm::dmat4(1.0), go);
                    for(size_t k = 0; k < g.vab.ghostClones.size(); k++) {
                        const AttachPose &cp = g.vab.ghostClones[k].pose;
                        const glm::dmat4 cmodel = glm::translate(cp.childPos)
                                                * glm::dmat4(cp.childRot);
                        DrawModelAt(cam, gm, g.partsshader, gt, cmodel, sunlight,
                                    1.0f, glm::dmat4(1.0), go);
                    }
                }
            }
        }
    }
}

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
#include "hsi.h"        // approach(): the strip figures the HSI card and gate ladder share (#1243)
#include "insolation.h"  // starFromBody/skyAtPlace: --sun-place asks the sky, not the pixels
#include "mesh.h"
#include "orbit.h"
#include "part.h"
#include "physics.h"   // debug_draw
#include "scene.h"     // sceneIs: the surface-mode hub owns its pitch stops (#1510)
#include "shader.h"
#include "skybox.h"
#include "surfmap.h"   // surfmapCompute (the M key's surface map)
#include "system.h"    // System (the body a view is taken in)
#include "terrainaudit.h"  // logTerrainMesh (--terrain-mesh)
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
    if(simWorld().time_accel > 0 && !ship->onRails) {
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
    // Wall-clock tau so the rumble rate does not scale with render fps; under
    // --sim-steps the draw count (and the camera pose / terrain LOD it asks for)
    // is tick-determined and replays (#475).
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
    // --shake-log at the --orbit-interval cadence. Under --sim-steps the numbers
    // follow the tick (replays); wall-clock tracks fps, so tests pin row count,
    // not amplitudes (#475).
    if(g.args.shake_log) {
        if(simWorld().logDue(kGateShake, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
            printf("[shakelog] t=%.3fs a=%.3f m/s2 amp=%.4f m "
                   "off=[%+.4f %+.4f %+.4f]\n",
                   simWorld().time, a, target,
                   g.shake_off.x, g.shake_off.y, g.shake_off.z);
            fflush(stdout);
        }
    }
}

// No camera state -- every scene can fill it, even the ones that paint no
// world (#235).
void updateShipView(Game &g) {
    Vehicle *ship = simWorld().ship;
    if(ship == nullptr) {
        g.hud.view.ship = nullptr;
        /* Unfilled snapshots read as zeros (shipview.h:15); these booleans are the
           only fields a later frame ACTS on, so a stale `true` from the ship that
           just left would light flight markers for nobody. */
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

    // The conic lives in the body's INERTIAL frame; comStateIn is the ONE
    // spelling of the lift (stasis + origin motion), valid from the rot frame
    // and a building bubble alike (#850).
    orbit_pos = pos;
    orbit_vel = vel;
    marker_vel = vel;
    Frame *bodyInertial = ship->m_parent->frame;
    assert(bodyInertial != nullptr);
    /* Lift BACK to the hull frame: marker_vel/marker_h_hat/marker_radial_hat are
       computed on the conic but drawn in the frame the hull lives in -- one
       spelling, since spelling it three ways is #892's bug in miniature. */
    assert(ship->frame == nullptr || bodyInertial == ship->frame->getNonRotFrame());
    auto lift = [ship, bodyInertial](glm::dvec3 v) {
        return ship->frame != bodyInertial
             ? glm::transpose(ship->frame->GetOrientRelTo(bodyInertial)) * v
             : v;
    };
    if(ship->frame != bodyInertial) {
        ship->comStateIn(bodyInertial, orbit_pos, orbit_vel);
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
    /* Plane angles are measured in the plane the orbit map draws, so the readout
       and ring cannot describe different planes; the target normal comes from the
       planner, so the map's "Target orbit" is the transfer's own target (#171). */
    view.target_h_hat = glm::dvec3(0.0);
    view.target_plane_ok = g.xferPlanner.targetPlaneNormal(ship->m_parent->frame,
                                                           view.target_h_hat);
    view.ref_plane = uiRefPlane(ship->m_parent->frame, o.h_hat,
                                view.target_h_hat, g.map.plane);
    plane = orbitPlaneAngles(o, view.ref_plane);
    distance = o.distance;
    speed = o.speed;
    /* Altitudes: the conic RADIUS needs no frame care, but the terrain HEIGHT
       direction must be the rotating frame (surf_pos), not pos -- a railed/high
       hull in the inertial frame differs by however far the body has turned
       (#674). */
    alt_asl = distance - ship->m_parent->seaLevelRadius();
    alt_agl = distance - ship->m_parent->GetTerrainHeight(glm::normalize(surf_pos));

    // Telemetry: conserved 2-body constants (drift = integrator error,
    // steps = burns/staging).
    energy_series.push(simWorld().time, o.energy);
    angmom_series.push(simWorld().time, o.ang_momentum);

    /* Attitude for the HUD's heading/pitch/roll and the chase basis is read in
       the ship's OWN axes (attitudeBasis) -- the frame the stick/slew laws turn it
       in and where `controller` sits; a surface-mounted wheel's frame would
       describe rotations no key asked for (#573). */
    const glm::dmat3 shipAxes = ship->attitudeBasis();   // [port, up, nose]
    up = shipAxes[1];
    facing = shipAxes[2];

    facing_dir = glm::normalize(facing);
    /* vel_dir = the CONIC's prograde (what the HUD marker points at); it reads
       marker_vel, not vel -- vel is frame-relative (zero on the pad), while a
       grounded ship's prograde is the ground's own motion. The *_ok flags mark
       "nothing to point at" (#870): where |omega x r| vanishes the conic speed is
       contact-solver residue (nonzero -> a bearing that wanders row to row), and
       exactly zero is worse -- glm's normalize then answers NaN into the markers. */
    view.prograde_ok = conicPrograde(marker_vel, vel_dir);
    /* The +/- normal markers and [planelog] nrm= take the plane from the CONIC's
       h_hat, NOT cross(pos, marker_vel): in a #850 building bubble (origin = the
       building) that cross is the hull's deck-offset x the station's velocity --
       large, and nowhere near the drawn ring. Gated by orbit.h's conicNormalOk,
       not the old `dot(h,h) > 0.5` (h_hat is unit-or-zero, so that only tested for
       zero; near-radial is r|v|sin(gamma), a large noise number, #900). */
    glm::dvec3 h = lift(o.h_hat);
    view.normal_ok = view.prograde_ok && conicNormalOk(o.ang_momentum, o.distance);
    view.marker_h_hat = view.normal_ok ? h : glm::dvec3(0.0);
    /* The +/- RADIAL pair takes the same lift as the normal (game.h, #892): for a
       body-centred frame pos and orbit_pos point the same way (no-op), but a #850
       building bubble's origin is the BUILDING, so pos there is the hull's
       offset-from-building, pointing where the hull sits rather than at the planet.
       radial_ok just means "there is a radius" (no noise floor needed); it keeps a
       zero vector off Billboard::Draw, whose normalize would answer NaN. */
    view.radial_ok = std::isfinite(distance) && distance > 0.0;
    view.marker_radial_hat = view.radial_ok ? lift(orbit_pos / distance) : glm::dvec3(0.0);

    /* Air-relative prograde (#498): airRelativeVel is the vector the drag law itself
       answers to, returned in THIS frame, so marker and forces cannot describe
       different directions -- marker_vel is the conic's velocity (mostly the ground's
       motion inside an atmosphere), off the nose for a plane flying dead on the air.
       airDensityAtCom (the authored shell) gates it to where it means something;
       kAoAFlowFloor is the aero's own "flow has a direction" test, the one the AoA
       readout dashes on, so a parked ship's jitter cannot give a random heading. */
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
    /* equirect.h's ONE local-horizontal basis (rotating frame): east is INCREASING
       longitude, which the map/rails/wind all mean (#688); cross(up,north) points the
       other way and mirrors heading east-west (#713). The helpers also hold at a
       pole, where an earlier projection collapsed to a zero vector and normalize()
       answered NaN into the Hdg: row and tick.cpp's s.hdg. */
    const glm::dvec3 surf_east = equirectEast(surf_up);
    const glm::dvec3 surf_north = equirectNorth(surf_up, surf_east);

    ver_speed = glm::dot(surf_vel, surf_up); // m/s, + = climbing
    hor_speed2 = glm::length(projectVecOntoPlane(surf_vel, surf_up)); // m/s
    /* Flight-path angle (#675): the CONIC's angle (orbit.h), what the ascent law
       steers and a loss plot scores against -- NOT ver_speed/hor_speed2, what the
       ground sees go past. NaN is not zero: below orbit.h's floor there is no angle,
       and [rec] dashes the column rather than plotting residue. */
    view.flight_path = flightPathAngle(o);

    const glm::dvec3 groundHed = glm::normalize(projectVecOntoPlane(surf_facing, surf_up));

    const double hedNorth = glm::dot(groundHed, surf_north);
    const double hedEast = glm::dot(groundHed, surf_east);
    heading = wrapAngleToPositive(atan2(hedEast, hedNorth));

    /* asin of a dot of two unit vectors: the dot can land at 1 + 1 ulp and asin of
       that is NaN straight into the navball's pitch -- hence asinUnit (#622). */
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
    /* !(x > 0) is the angmath.h door law (#1416): a NaN sun_d survives a <= test and
       rides fade into g.sky_fade, which only a teardown clears now (#1484) -- one NaN
       frame is a broken sky for the rest of the session (#1481). */
    if(!(sun_d > 0.0)) { return 1.0f; }   // inside the star: nothing to fade to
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
    // --sky-dim-log: gate AND fade follow the tick under --sim-steps (replays);
    // wall-clock fade=/gain= still track frame rate (#475).
    if(g.args.sky_dim_log && simWorld().logDue(kGateSkyDim, g.logClockMs(), 200)) {
        std::printf("[skydim] t=%.1fs sun_off=%.1f limb=%.1f in_view=%.2f "
                    "lit=%.2f fade=%.2f gain=%.3f\n", simWorld().time,
                    axl * 180.0 / std::numbers::pi,
                    limb * 180.0 / std::numbers::pi, in_view, lit, t, gain);
        std::fflush(stdout);
    }
    return gain;
}

/* Ship-side half of the state pass: g.hud.view, the transfer planner, the P/M
   one-shots. `com` is the caller's; get_center_of_mass() is O(1) (cached centre,
   does not walk the part tree), so updateShipView() re-taking it is not a second
   bill. */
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

/* Local vertical at the flown ship, in the render frame: the bubble's deck normal
   inside a SoI bubble, the parent's radial elsewhere. The ONE spelling of that
   choice -- the EVA basis below asks for it too -- so the camera frame and #876's
   roll=/pole= cannot drift. normalize(COM) is wrong inside a bubble (origin is the
   building metres away, so "radial" swings as the ship taxies).
   False with no ship (title view), a body focus (turntable uses the body's spin
   frame), or at the frame origin with no bubble; callers keep their own fallback. */
static bool focusLocalVertical(Game &g, glm::dvec3 &lv) {
    Vehicle *ship = simWorld().ship;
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

/* Blend two turntable bases by slerp, scaling the short-way rotation by t. Both
   must be orthonormal det +1 (what glm's quat(mat3) wants); a skewed mixture still
   yields a matrix mat3_cast hides, hence the assert. Known edge: near-ANTIpodal
   bases at t~0.5 make slerp's axis unstable and flip the frame (needs a grounded
   inverted hull mid-blend). */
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

/* How far the turntable may dip the camera below the ground frame's plane, rad:
   down to kCamDeckClearanceM above the deck the SHIP stands on, no further. An
   angle (what the turntable speaks), so zooming out does not buy more sky. Scaled
   by w; Camera owns the kPitchLimit cap. A COM below the clearance (a low rover)
   stops AT the COM plane -- the clamp measures the ship, not the terrain. Only the
   deck under the ship; terrain under the CAMERA is #916. */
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

/* Ground-frame weight for a ship-focus turntable: 1 = north-up surface frame,
   0 = the hull's attitude. Damped so a bouncy landing cannot snap it; snapped (not
   eased) on a ship's first framing so a paused boot does not open on a frame that
   then slides. Keyed on isGrounded() (the same tolerance science calls Landed), not
   an altitude band. The latch is sticky-in, instant-out: isGrounded() is a tolerance
   and the camera is loud, so the surface frame engages only after kCamSettleS of
   stillness; once engaged, staying grounded keeps it (the timer gates ENTRY, not
   ownership). */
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

/* State half of the 3D pass. The terrain LOD owns the ground's Bullet collision
   bodies, so skipping it changes collision outcomes, not just pixels (#24). */
/* [sun] for --sun-place: the star's elevation over a named place, from the frames the
   sim holds. Dash both columns for a body with no star rather than print 0, which
   reads as sunrise -- a different answer from "there is no sun here". */
static void logSunPlace(Game &g, TerrainBody *planet)
{
    StarFromBody sv;
    if(g.sun != nullptr && g.sun->frame != nullptr && planet->frame != nullptr
       && planet->frame->getRotFrame() != nullptr) {
        sv = starFromBody(planet->frame->root_pos, g.sun->frame->root_pos,
                          planet->frame->getRotFrame()->root_orient);
    }
    const double lon = g.args.sun_place[0], lat = g.args.sun_place[1];
    // The CLI speaks degrees, equirect.h speaks radians: passing one as the other
    // answers a different place (250 deg became 284 deg, and 25 deg of latitude
    // became -8), and the row still looks plausible.
    const SkyAtZenith sk = skyAtPlace(sv, glm::radians(lon), glm::radians(lat));
    char elev[16], subsolar[24];
    if(sk.valid) { snprintf(elev, sizeof elev, "%+.2f", glm::degrees(sk.elev_rad)); }
    else { snprintf(subsolar, sizeof subsolar, "-"); snprintf(elev, sizeof elev, "-"); }
    if(sv.valid) {
        double ss_lon = 0.0, ss_lat = 0.0;   // radians, from equirectLonLat
        subsolarLonLat(sv, ss_lon, ss_lat);
        snprintf(subsolar, sizeof subsolar, "%+.2f,%+.2f",
                 glm::degrees(ss_lon), glm::degrees(ss_lat));
    }
    std::printf("[sun] t=%.1fs body=\"%s\" place=%+.5f,%+.5f elev=%s deg subsolar=%s\n",
                simWorld().time, planet->name.c_str(), lon, lat, elev, subsolar);
}

void refreshWorld(Game &g) {
    Vehicle *ship = simWorld().ship;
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
    /* focusSpin/focusPole: the body-focus branch's spin orientation and pole,
       re-read by --cam-log. Hoisted so the log uses the SAME frame the view was
       built from (a second derivation drifts, #1301); identity when ship-focused,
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
            /* A ship focus owns the whole sky again: the deck stop (#876) narrows
               only the +side, so the -side returns to the pole. Writing this once
               here (not beside each downLimit) keeps a backdrop's band (#1301) from
               surviving the switch into flight. */
            camera->upLimit = Camera::kPitchLimit;
            if(ship->isEva()) {
                // North-up on the kerbal's up, tangent plane from the WORLD axes:
                // the frame's orient spins with the planet, and the kerbal's own
                // axes would feed back into its attitude law.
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
            /* The orbit camera wants ref = [azimuth-0 column, 90 deg CCW column,
               up]. Fed (nose, port, up): attitudeBasis() columns are [port, up,
               nose], NOT [right, up, nose], so yaw 0 parks the camera in front of
               the hull and a right-drag walks it to port (#1365 wants eyes there).
               Nose-as-up is deliberate. Attitude is right in the air, wrong on the
               pad (this column is lateral axis 1 -> pole on the horizon); grounded,
               groundFrameWeight leans toward the north-up basis. */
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
            /* Body focus = the title/space-center backdrop, the whole globe, nobody
               steering. The turntable's up is ref's THIRD column, so build the basis
               around the pole. A body's spin axis is local +Y but its meshes are
               authored about +Z, so the spin frame's orient carries the pole in its
               SECOND column -- handing that over straight made the backdrop orbit on
               its side (#1301). Build FROM spinAxisRelTo() (the ONE spelling of the
               pole, carrying a moon's tilt) not by permuting columns; mer x (pole x
               mer) = pole keeps it right-handed, pitch 0 over the equator north-up. */
            const glm::dmat3 spin = b->frame->getRotFrame()->GetOrientRelTo(rf);
            const glm::dvec3 pole = b->frame->spinAxisRelTo(rf);
            /* The backdrop is turned back about the pole by this RATE (not a fraction
               of the spin) per second of SIM time, so the surface creeps through the
               frame instead of one meridian freezing -- sim time deliberately, so a
               warped backdrop keeps the world's clock. A taste figure pinned by e2e
               render/1301-a; re-tuning is a deliberate edit. */
            constexpr double kBackdropDriftRadS = 0.03;
            focusSpin = spin;
            focusPole = pole;
            /* The surface-mode hub rides its own ground-locked anchor (#1509/#1510),
               set HERE before ComputeView and the LOD pass (else the LOD sees the
               body-centred Follow() pose). Its stops too: the band clamps pitch. */
            if(sceneIs(g, SceneId::SpaceCenter) && b->surface.hub_camera.surface) {
                hubSurfaceFrameRf(g, camera->focusPoint, camera->ref);
                camera->downLimit = 0.0;
                camera->upLimit = Camera::kPitchLimit;
            } else {
                const glm::dvec3 mer =
                    glm::dmat3(glm::rotate(-kBackdropDriftRadS * simWorld().time, pole)) * spin[0];
                camera->ref = glm::dmat3(mer, glm::cross(pole, mer), pole);
                // Tripwire on the two facts the frame is built from: the pole is the
                // pole (unit) and the drift is about it (mer stays in the equatorial
                // plane). Either failing means the backdrop is back on its side.
                assert(glm::length(pole) > 0.999 && glm::dot(pole, mer) < 1e-9);
                /* The pitch band, both ways: over a whole globe the pole is something to
                   look AT, not somewhere to stand, so a drag stays near the equatorial
                   plane (#1301); ±20 deg reaches mid-latitude weather without the pole. */
                camera->downLimit = Camera::kBackdropPitchBand;
                camera->upLimit = Camera::kBackdropPitchBand;
            }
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

    // Render frame origin = the ship's COM; draw sites shift by -renderOrigin.
    camera->renderOrigin = com;
    camera->ComputeView();

    // The cache GeoPatch::Draw composes into its modelview (terrain.cpp).
    for(auto&& planet : planets) {
        planet->transform = planet->frame->GetBodyDrawTransform(rf);
    }

    /* --free-cam-llh names a PLACE, which needs the body transform: resolve it
       after that transform loop and before the LOD pass below reads the camera,
       so the tree grows around the shot rather than around the orbit camera. */
    if(camera->free_cam_llh_pending) {
        camera->free_cam_llh_pending = false;
        const std::vector<double> &llh = g.args.free_cam_llh;
        const std::vector<double> &look = g.args.free_cam_look;
        if(localBody != nullptr && llh.size() == 3) {
            glm::dvec3 p, up, east, north;
            localBody->mapPointPose(llh[0], llh[1], llh[2], p, up, east, north);
            /* A place alone does not say what to look at, and the orbit camera's
               direction is the ship's, not the shot's: no --free-cam-look means
               north along the local horizon. */
            glm::dvec3 f, u = up;
            if(look.size() == 2 || g.args.free_cam_fwd.empty()) {
                constexpr double d2r = std::numbers::pi / 180.0;
                const double az = (look.size() == 2 ? look[0] : 0.0) * d2r;
                const double el = (look.size() == 2 ? look[1] : 0.0) * d2r;
                f = std::cos(el) * (std::cos(az) * north + std::sin(az) * east)
                  + std::sin(el) * up;
            } else {
                f = camera->GetForward();
                u = camera->up;
            }
            camera->setFreePose(p, f, u);
            printf("[freecam] place %+.5f %+.5f +%.0f m, look %+.1f az %+.1f el "
                   "-> pos %.0f %.0f %.0f fwd %.4f %.4f %.4f\n",
                   llh[0], llh[1], llh[2],
                   look.size() == 2 ? look[0] : 0.0, look.size() == 2 ? look[1] : 0.0,
                   p.x, p.y, p.z, camera->GetForward().x, camera->GetForward().y,
                   camera->GetForward().z);
        } else {
            printf("[freecam] --free-cam-llh: no local body to measure the place from\n");
        }
    }

    for(auto&& planet : planets) {
        // LOD may post async subdivision jobs; their continuations run in
        // jobs.poll() BEFORE the paint pass draws. --terrain-sync builds them
        // inline instead, which is what makes the counts below pinnable.
        planet->Update(camera, g.args.terrain_px, g.jobs, g.args.terrain_sync);

        /* --terrain-log: the local body's tree as the LOD left it. deep_off is the
           camera-to-nearest-deepest-leaf distance; collision counts patches at
           collider_depth, not leaves: a whole level reads 4x its leaves (#1576).
           Under --sim-steps the tree REQUESTS the same patches but the
           workers' hand-back timing is machine-dependent, so counts are not pinn-able
           (#475) -- unless --terrain-sync built them inline. */
        if((g.args.terrain_log || g.args.terrain_mesh || !g.args.sun_place.empty())
           && planet == localBody && planet->ready) {
            const Uint32 now_ms = g.logClockMs();
            // One gate for these three rows: they get read together, and a second
            // logDue on the same gate in the same frame answers false.
            if(simWorld().logDue(kGateTerrain, now_ms, simWorld().orbit_log_interval_ms)) {
                const TerrainLodStats s =
                    planet->lodStats(planet->CameraInBodyFrame(camera));
                if(g.args.terrain_log) {
                    printf("[terrain] t=%.1fs body=\"%s\" patches=%d deepest=%d "
                           "max_depth=%d collider=%d collision=%d deep_off=%.6g m "
                           "cam_r=%.6g m camcol=%d inflight=%d "
                           "relief_over=%d relief_ratio=%.2f\n",
                           simWorld().time, planet->name.c_str(), s.patches, s.deepest,
                           planet->max_depth, planet->collider_depth, s.collision,
                           s.deep_off, s.cam_r, s.camcol, s.inflight,
                           s.relief_over, s.relief_ratio);
                }
                if(g.args.terrain_mesh) { logTerrainMesh(planet, simWorld().time, s.cam_r, s.deep_off); }
                /* elev is the GEOMETRIC horizon, so a hill can still shadow a frame
                   this calls day; --sky-dim-log's lit= is the hull's own shadow ray. */
                if(!g.args.sun_place.empty()) { logSunPlace(g, planet); }
                fflush(stdout);
            }
        }
    }

    refreshShipState(g, com);

    /* --cam-log: the camera as this frame left it, so a --sim-mouse drag that
       never reached it cannot pass silently. rmb=/mmb=/cap= are events.cpp's mouse
       gates -- a case can tell "the gesture was swallowed" from "the camera ignored
       it." Under --sim-steps rows AND pose replay; wall-clock tracks fps, so pin
       which rows print, not their numbers (#475). */
    if(g.args.cam_log) {
        const Uint32 now_ms = g.logClockMs();
        if(simWorld().logDue(kGateCam, now_ms, simWorld().orbit_log_interval_ms)) {
            const char *mode = camera->mode == CAM_ORBIT ? "orbit"
                             : camera->mode == CAM_FREE  ? "free" : "first";
            /* --cam-log field legend. yaw/pitch/dist say where the turntable is,
               not whether the picture reads; these are measured against the local
               vertical (deck normal in a bubble, parent radial outside it):
                 up/lv   camera up and the local vertical (render frame).
                 roll    lv in the camera basis: 0 = screen up IS world up, +-90 =
                         horizon up the screen. Ill-conditioned looking down lv.
                 pole    turntable yaw axis (ref Z) vs lv: ~0 = drag sweeps horizon,
                         ~90 = drag rolls the image while fwd barely moves.
                 ax1     same axis vs the hull's lateral axis 1: 0 = hull holds the
                         turntable, 90 = surface frame does (works when pole can't).
                 spin/lon  body-focus only (see below): the backdrop's alignment.
                 gf      ground-frame weight (1 = surface frame, 0 = hull attitude).
                 camh    height above the plane THROUGH THE COM (not below terrain).
                 pan/aim aim offset and where it puts the focus; aim is in the view's
                         basis, so invariant to orbit/zoom/hull pose.
                 pin     pitch clamp holding (hi/lo are the live stops); a row sits
                         AT a stop, never past. Meaningless unless mode=orbit.
               lv/roll/pole/camh dash without a local vertical; spin needs a body
               focus; pole/gf/pin also dash in free/first person. */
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
            /* spin_deg: the backdrop's up-alignment number (pole= dashes for a body
               focus, exactly where it is needed). 0 = over the equator pole up,
               90 = the globe on its side (#1301). */
            const TerrainBody *camFocusBody = g.focusTargets[g.focusBody].body;
            const double spin_deg = orbit && camFocusBody
                ? acosUnit(glm::dot(base_ref[2], focusPole)) * rad2deg
                : 0.0;
            /* lon_deg: camera longitude in the body's equatorial frame (0 = prime
               meridian faces camera). -spin[2] = cross(pole, spin[0]), the direction
               90 deg along the spin from spin[0], so no second pole derivation. The
               ±20 deg band keeps the projection off the pole, where azimuth is undefined. */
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
            /* pan=/aim= (#919): aim is the focus's offset from the view line in the
               camera's own basis (right/up orthonormal from buildView, focusPoint
               includes the shake offset), so a panned row reads moved aim, unmoved
               position (dist/yaw/pitch/camh unchanged). */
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
                   simWorld().time, mode, g.focusTargets[g.focusBody].name,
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

/* Orbital-plane overlay (Settings "Orbital plane"): a ring in the ship's orbital
   plane, a ring in the map's reference plane (the dihedral is the Inc the map/HUD
   print), and a tick where they cross -- the node line, where a plane change is
   cheapest. CAMERA-CENTRED like the reference circles: translation dropped, rings
   fix orientation only. The caller binds g.lineshader and passes proj * dmat3(view). */
static void drawOrbitPlane(Game &g, const glm::dmat4 &VP) {
    Vehicle *ship = simWorld().ship;
    /* Orbit state and ref plane live in the focus body's INERTIAL frame; the render
       frame may be ROTATING (rings turn with the ground -- the point when flying).
       Assert that pairing, not just non-nullness: a mismatch skews the rings silently. */
    assert(ship->m_parent != nullptr && ship->m_parent->frame != nullptr
           && ship->m_parent->frame == ship->frame->getNonRotFrame());
    Frame *inertial = ship->m_parent->frame;
    const OrbitElements &o = g.hud.view.o;
    const glm::dvec3 &h_hat = o.h_hat;
    if(glm::dot(h_hat, h_hat) < 0.5) { return; }   // radial / degenerate state
    /* A ship resting on the ground has no conic plane (its h_hat is the ground's
       circle, so the ring would be the equator wearing an orbit's name). FLYING is
       not this case: a suborbital arc has a real plane -- don't refuse it here. */
    if(ship->isGrounded()) { return; }
    const glm::dmat3 to_inertial = ship->frame->GetOrientRelTo(inertial);
    const glm::dvec3 n_orb = glm::transpose(to_inertial) * h_hat;
    const glm::dvec3 n_ref = glm::transpose(to_inertial) * g.hud.view.ref_plane.n_hat;
    // Same convention as orbitPlaneAngles: n_ref x h_hat is the ASCENDING node.
    const glm::dvec3 node = glm::cross(n_ref, n_orb);
    /* Coplanar (ref plane IS the orbit plane, or a genuinely equatorial orbit) means
       one ring and no node. Reuse the HUD's own gate, not a second threshold:
       rotation preserves |node|, so ticks and the LAN dash cannot disagree. */
    const bool coplanar = !g.hud.view.plane.node_ok;
    glm::dvec3 u, v;
    planeTangentBasis(n_orb, coplanar ? glm::dvec3(0.0) : node, u, v);
    // The ring mesh is the XY circle, so the basis columns map +X -> u, +Y -> v,
    // +Z -> the plane normal.
    g.lineshader->setUniform_mat4(Line2U::MVP, VP * glm::dmat4(glm::dmat3(u, v, n_orb)));
    g.lineshader->setUniform_vec4(Line2U::Color, glm::vec4(0.0f, 1.0f, 1.0f, 0.5f));  // orbit: cyan
    g.ref_circle_xy->Draw(GL_LINE_LOOP);
    if(!coplanar) {
        // Pin both bases to the node line: each ring then has a vertex on the
        // crossings, and the ticks sit at the ring's +/-X -- the same u for both
        // planes, so one marker mesh serves either basis.
        planeTangentBasis(n_ref, node, u, v);
        g.lineshader->setUniform_mat4(Line2U::MVP, VP * glm::dmat4(glm::dmat3(u, v, n_ref)));
        g.lineshader->setUniform_vec4(Line2U::Color, glm::vec4(1.0f, 1.0f, 0.0f, 0.5f));  // reference: yellow
        g.ref_circle_xy->Draw(GL_LINE_LOOP);
        // Basis pinned to the node line, so the +X tick is the ascending side: the
        // orbit map's own green/red (constants.h) at this overlay's alpha.
        g.lineshader->setUniform_vec4(Line2U::Color, glm::vec4(kNodeAnRgb[0], kNodeAnRgb[1],
                                                   kNodeAnRgb[2], 0.8f));
        g.ref_node_an->Draw(GL_LINES);
        g.lineshader->setUniform_vec4(Line2U::Color, glm::vec4(kNodeDnRgb[0], kNodeDnRgb[1],
                                                   kNodeDnRgb[2], 0.8f));
        g.ref_node_dn->Draw(GL_LINES);
    }
    /* --plane-log: the two normals as this frame drew them, in the RENDER frame.
       inc is rotation-invariant (matches [orbitlog]); the components match [mapdump]
       only when the render frame IS inertial -- in the rot frame they match the body's
       axes (equator normal = +Y). */
    if(g.args.plane_log) {
        const Uint32 now_ms = g.logClockMs();
        if(simWorld().logDue(kGatePlane, now_ms, simWorld().orbit_log_interval_ms)) {
            const double inc = acosUnit(glm::dot(n_orb, n_ref));
            /* The vectors the flight markers were placed FROM (render frame), so a
               marker off its plane shows here. prg (the conic's velocity turned into
               this frame) must lie IN the ring's plane. nrm is what the +/- pair points
               at -- since #870 it is n_orb's own lift, so it agrees by construction. A
               dash is the same absence the player sees. */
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
            /* rdl = the radial pair's direction, printed unconditionally: the one of the
               three that always has an answer (the focus-to-hull line needs no speed or
               plane). In a bubble frame it is the only one showing the LIFT -- pos there
               is the hull's offset from the DECK, pointing where the building parked it. */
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
                   simWorld().time, ship->frame->building ? "bubble"
                         : (ship->frame->isRotFrame() ? "rot" : "inertial"),
                   refPlaneName(g.hud.view.ref_plane.mode), inc * 180.0 / std::numbers::pi,
                   n_orb.x, n_orb.y, n_orb.z, n_ref.x, n_ref.y, n_ref.z,
                   node.x, node.y, node.z, coplanar ? "-" : "drawn",
                   prg_s, nrm_s, rdl_s);
            fflush(stdout);
        }
    }
}

/* Additive plume strip (engine_plume mesh + texture), shared by every plume pass
   -- engine, per-nozzle RCS, EVA COM puff: partsshader with authoring uniforms
   pinned, additive blend, no depth writes, no culling (a one-sided quad). */
static void drawPlumeQuad(Game &g, const glm::dmat4 &Model, const glm::dmat4 &View,
                          const glm::mat4 &Projection) {
    glm::mat4 ModelViewFloat = View * Model;
    g.partsshader->Bind();
    g.partsshader->setUniform_mat4(PartsU::MVP, Projection * ModelViewFloat);
    g.partsshader->setUniform_mat4(PartsU::Normal, glm::mat4(1.0)); // identity (GLM 1.0.0+: default ctor is zero)
    g.partsshader->setUniform_vec3(PartsU::LightDirection, glm::vec3(0, 0, 1));
    // Pin the shadow/alpha/tint/flat uniforms rather than inherit the
    // last part draw's values. flatLight = 1: the plume texture IS the light
    // (#1735), so nozzle orientation cannot dim it.
    g.partsshader->setUniform_vec1(PartsU::Shadow, 1.0f);
    g.partsshader->setUniform_vec1(PartsU::Alpha, 1.0f);
    g.partsshader->setUniform_vec3(PartsU::Tint, glm::vec3(1, 1, 1));
    g.partsshader->setUniform_vec1(PartsU::FlatLight, 1.0f);
    setPartEnv(g.partsshader, PartEnv());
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
    g.lineshader->setUniform_mat4(Line2U::MVP, VP * model);
    g.lineshader->setUniform_vec4(Line2U::Color, col);
    g.cam_gizmo_seg->Draw(GL_LINES);
}

/* --cam-gizmo: the frames the orbit camera is built from, painted where the player
   can see them (#876 -- orientation, not numbers: a yaw axis on the horizon or a
   drag that is really a roll stay invisible in --cam-log unless you know the dot()).
   Axes hang off the focus. red = ref X (where yaw 0 puts the camera), green = ref Y,
   blue (both ways) = ref Z (the yaw axis / turntable's pole), white = camera up,
   yellow = the ship's local vertical. Blue along yellow: a drag sweeps the horizon;
   blue across it: the same drag rolls the picture. The gizmo shows the LIVE ref
   (wobble included); --cam-log's pole= prints the pre-wobble ref's angle. */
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

/* #1146: the docking approach ladder -- squares normal out of the intended port's presented
   face, oriented with the port, so the line to fly and the mouth angle live in the world, not
   just as numbers in the Docking window. Rungs are a fixed WORLD size (the opposite of the
   screen-size billboards): the shrinkage IS the reading, so this is the last-20-m tool and the
   target mark stays the one for orbital range; nothing culls on range yet. Depth is left ON --
   the caller is the opaque world pass, so a rung behind the target is hidden BY it. The gate is
   ASKED, not re-derived: dockSituation() is the Docking window's verdict, so a refused mate
   never gets a guide and every drawn pair is same-frame (no frame lift to get wrong). The
   refusals that DO draw are the geometric ones the ladder helps fix; that split is
   Vehicle::dockGuideWanted(), pinned by tests/test_dock.cpp. */
/* #1603: ONE white frame, hopping the ladder rung to rung rather than marking where the hull
   sits level -- the rungs already gauge distance, so a second distance marker was one too many.
   Phase is SIM time: a paused world freezes it and two runs at one t paint alike. */
static constexpr double kLadderPulseHz = 3.0;

// 1-based rung index, walking INWARD from the far rung to the near one and wrapping there.
// 0 = the ladder laid nothing, so there is no rung to hop.
static int ladderPulseRung(double time, int rungs) {
    if(rungs < 1) { return 0; }
    return rungs - (int)std::fmod(time * kLadderPulseHz, (double)rungs);
}

static void drawDockLadder(Game &g) {
    Vehicle *ship = simWorld().ship;
    const Vehicle::DockSit s = ship->dockSituation();
    if(!Vehicle::dockGuideWanted(s.why)) {
        /* #873's lesson: say why nothing is drawn, in the same word the window uses, rather
           than letting "stopped" look like "never ran". */
        if(g.args.dockhud_log
           && simWorld().logDue(kGateDockHud, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
            printf("[dockhud] t=%.1fs drawn=0 why=%s\n", simWorld().time,
                   Vehicle::dockWhyToken(s.why));
            fflush(stdout);
        }
        return;
    }
    /* arm/target are non-null and same-frame: dockSituation() just certified it (including
       that the target still carries this port), so no extra belt here. The ladder's distance
       is FACE to FACE -- the same two faces the capture gate measures, not port-centre or COM
       (which jumped metres when a stage press dropped the port). faceout IS [dock]'s d= for
       an on-axis pair, and near= names the rung sitting at that gap; the paint marks neither. */
    const glm::dvec3 targetPos = s.b->partPos(s.target);
    const glm::dvec3 armFace = Vehicle::dockFace(
        s.arm, ship->partPos(s.arm), ship->partRot(s.arm), targetPos).face;
    const Vehicle::DockLadder lad = s.b->dockLadder(s.target, armFace);
    assert(lad.valid);
    Camera *camera = g.camera;
    const glm::dvec3 org = lad.face - camera->GetRenderOrigin();
    const double faceout = glm::dot(armFace - lad.face, lad.axis);
    const int nearRung = Vehicle::dockRungAt(faceout);
    const int pu = ladderPulseRung(simWorld().time, Vehicle::kDockRungCount);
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
        g.lineshader->setUniform_mat4(Line2U::MVP,
            VP * glm::translate(c) * glm::dmat4(glm::dmat3(lad.ru * s2, lad.rv * s2, lad.axis)));
        g.lineshader->setUniform_vec4(Line2U::Color, (i == pu)
            ? glm::vec4(1.0f, 1.0f, 1.0f, 0.9f)      // the one white frame, whichever rung it is on
            : glm::vec4(0.25f, 0.9f, 1.0f, 0.45f));  // cyan, like the plane overlay
        g.ladder_sq->Draw(GL_LINE_LOOP);
    }
    if(!hadBlend) { glDisable(GL_BLEND); }   // leave the world pass's state as we found it
    glDepthMask(hadDepthWrite ? GL_TRUE : GL_FALSE);
    glLineWidth(1.0f);   // global state: the next GL_LINES drawer inherits it
    if(g.args.dockhud_log
       && simWorld().logDue(kGateDockHud, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
        /* What the rungs were PLACED by. face/axis are in the active ship's frame (the gate
           confirmed the target shares it); axis is a unit vector a case can hold against the
           port's bore. faceout = the gap between the two PRESENTED faces along the target's
           bore -- signed, [dock]'s d= for an on-axis pair, NOT a camera range. near =
           dockRungAt(faceout); 0 = level with no rung (behind the face or past the 20 m the
           ladder reaches). drawn= is this function's decision, not a GPU receipt. Paint pass
           only: --no-paint prints nothing. */
        printf("[dockhud] t=%.1fs target=\"%s\" port=%s why=%s rungs=%d edge=%.2f m "
               "step=%.2f m face=[%.3f %.3f %.3f] m axis=[%.4f %.4f %.4f] "
               "faceout=%.3f m near=%d drawn=1 pulse=%d rungs\n",
               simWorld().time, s.b->displayName().c_str(), s.target->def->name.c_str(),
               Vehicle::dockWhyToken(s.why),
               Vehicle::kDockRungCount, Vehicle::kDockRungEdge,
               Vehicle::kDockRungStep, lad.face.x, lad.face.y, lad.face.z,
               lad.axis.x, lad.axis.y, lad.axis.z, faceout, nearRung, pu);
        fflush(stdout);
    }
}

/* The card's distance along the deck, as [gatehud] says it. Dashed when the row never got a
   measurement (no target, another world) rather than reading 0 like a hull on the threshold.
   Printed on BOTH arms so a case can pin where the ladder switches on. */
static std::string alongText(const hsi::Read &r) {
    if(r.why != hsi::Read::Measured) return "-";
    char buf[32];
    snprintf(buf, sizeof buf, "%.1f m", r.along);
    return buf;
}

/* #1345: approach gates -- the docking ladder's squares at aircraft scale, laid along a
   runway's 3 deg funnel so the line to fly is in the world, not just an HSI needle. Like the
   docking ladder it is ASKED, not re-derived: hsi::approach() is the one call that turns the
   TARGET window's ground row into a Runway, the hull's state in the strip's spin frame, and
   the card's verdict -- a painter rebuilding any of it would lay gates at a different airfield
   than the card reads. So the gates refuse exactly when the glidescope bar does (past the
   tangent plane's reach there is no 3 deg line). The step grows with range (hsi::gateStep) so
   the ladder changes rung in visible jumps rather than resizing every frame -- what makes it
   read as a ruler. */
static void drawApproachGates(Game &g) {
    const hsi::Approach a = hsi::approach(simWorld().ship, g.hsiSite(), simWorld().time);
    const bool logDue = g.args.gatehud_log
                     && simWorld().logDue(kGateGateHud, g.logClockMs(), simWorld().orbit_log_interval_ms);
    if(!a.gates.valid) {
        /* #873's lesson: say why nothing is drawn, in the card's own words. funnel= is the
           card's column (hsi::funnelToken): "none" = a pad with no funnel, "outofreach" = the
           tangent-plane refusal. why= says the pairing never reached the ruler; end= is the
           fourth way it can stop (no measurable end -> no threshold to lay gates off). */
        if(logDue) {
            StaticBuilding *site = g.hsiSite();
            printf("[gatehud] t=%.1fs site=\"%s\" why=%s funnel=%s end=%s gates=0 along=%s laid=0 drawn=0\n",
                   simWorld().time, site ? site->display_name.c_str() : "",
                   hsi::whyToken(a.read.why), hsi::funnelToken(a.read),
                   hsi::endToken(a.read),
                   alongText(a.read).c_str());
            fflush(stdout);
        }
        return;
    }
    const hsi::GateLadder &L = a.gates;
    Camera *camera = g.camera;
    /* The lift: the Runway, hull state and gates are all in the body's SPIN frame (where the
       strip stands still and measure() worked); the paint pass works in the render frame
       (origin = ship's COM). Same as StaticBuilding::Draw -- subtracting the render origin
       before the float32 cast keeps a body-centred number out of a float matrix. */
    const glm::dmat3 O = a.frame->GetOrientRelTo(simWorld().ship->frame);
    const glm::dvec3 off = a.frame->GetPositionRelTo(simWorld().ship->frame)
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
    const int pu = ladderPulseRung(simWorld().time, L.count);
    int laid = 0;
    for(int n = 1; n <= L.count; n++) {
        /* The same square the docking ladder draws, scaled to the gate rather than a rung:
           wide by tall (an airframe is wider than tall). gateLadder() stops where the plane
           stops answering, so no square stands on ground the card refuses (#1341). */
        const glm::dvec3 c = base + dd * (L.step * n);
        g.lineshader->setUniform_mat4(Line2U::MVP,
            VP * glm::translate(c) * glm::dmat4(glm::dmat3(du * L.wide, dv * L.tall, dd)));
        g.lineshader->setUniform_vec4(Line2U::Color, (n == pu)
            ? glm::vec4(1.0f, 1.0f, 1.0f, 0.9f)      // the one white frame (#1603)
            : glm::vec4(0.45f, 0.85f, 0.55f, 0.4f)); // green, so it reads as ground equipment
        g.ladder_sq->Draw(GL_LINE_LOOP);
        laid++;
    }
    if(!hadBlend) { glDisable(GL_BLEND); }   // leave the world pass's state as we found it
    glDepthMask(hadDepthWrite ? GL_TRUE : GL_FALSE);
    glLineWidth(1.0f);   // global state: the next GL_LINES drawer inherits it
    if(logDue) {
        /* What the gates were PLACED by. base/dir are in the RENDER frame (ship-relative,
           like [dockhud]'s face=) -- the frame the draw call was handed; ru/rv fold into the
           model matrix, not printed. out = the hull's distance down the funnel measured ON
           the ladder (not the card's along=, not a camera range). gates= how many were LAID
           (ten rungs cut short where the plane stops answering); near=0 = level with no gate.
           laid= counts the Draw calls -- the one way stdout sees the LOOP bound, so a painter
           walking the full ten reddens a CHECK. Paint pass only. */
        StaticBuilding *site = g.hsiSite();
        const double out = glm::dot(a.hullPos - L.base, L.dir);
        printf("[gatehud] t=%.1fs site=\"%s\" why=%s funnel=%s end=%s gates=%d along=%s step=%.1f m "
               "wide=%.1f m tall=%.1f m base=[%.3f %.3f %.3f] m dir=[%.4f %.4f %.4f] "
               "out=%.1f m near=%d laid=%d drawn=1 pulse=%d rungs\n",
               simWorld().time, site ? site->display_name.c_str() : "",
               hsi::whyToken(a.read.why), hsi::funnelToken(a.read),
               hsi::endToken(a.read),   // "chosen" on every laid row: gateLadder() refuses else (#1287)
               L.count, alongText(a.read).c_str(), L.step, L.wide, L.tall,
               base.x, base.y, base.z, dd.x, dd.y, dd.z, out, L.nearGate, laid, pu);
        fflush(stdout);
    }
}

/* [padshadow] (#1479): one pad's lit verdict exactly as its shader gets it, beside the
   star's height over that pad's own horizon, and march=1 when the frame re-ran the ray
   instead of reusing the verdict. Dash for elev = this pad has no horizon to measure. */
static void printPadShadow(const Game &g, const StaticBuilding &p) {
    char elev_s[32];
    if(p.shadowElevDeg == StaticBuilding::NoHorizon) {
        snprintf(elev_s, sizeof elev_s, "-");
    } else {
        snprintf(elev_s, sizeof elev_s, "%.2f", p.shadowElevDeg);
    }
    std::printf("[padshadow] t=%.1fs id=%s body=%s elev=%s deg lit=%d march=%d driven=%d\n",
                simWorld().time, p.id.c_str(), p.parent ? p.parent->name.c_str() : "",
                elev_s, p.shadowSeen > 0.5f ? 1 : 0, p.shadowMarched ? 1 : 0,
                p.driven() ? 1 : 0);
    std::fflush(stdout);
}

/* Paint half of the 3D pass (#212). The postfx Begin/End pair lives in main.cpp
   around the clear and this call: no path leaves an FBO bound with no blit. */
void paintWorld(Game &g) {
    TransferPlanner &planner = g.xferPlanner;
    Vehicle *ship = simWorld().ship;
    Frame *rf = ship ? ship->frame : g.home->frame;
    TerrainBody *localBody = ship ? ship->m_parent : g.home;
    const std::vector<TerrainBody *> &planets = g.sys.bodies;
    TerrainBody *sun = g.sun;
    Camera *camera = g.camera;

    ShipView &view = g.hud.view;
    glm::dvec3 &vel = view.vel;
    glm::dvec3 &facing = view.facing;

    const glm::dvec3 com = ship ? ship->get_center_of_mass() : glm::dvec3(0.0);

    /* Being under a mesh sea is a mode of the whole frame, not of one shell: no
       stars, no deck, no sky dome, no rings on the world the camera is inside of. */
    const bool underwater = localBody != nullptr
                         && localBody->cameraUnderwater(camera);

    // Starfield first as pure background: depth test and write off, one pass
    // regardless of how many bodies the scene has.
    if(g.draw_starfield && !underwater) {
        glDepthMask(GL_FALSE);
        glDisable(GL_DEPTH_TEST);
        g.skybox->Draw(camera, g.skyboxshader, sun->frame->GetOrientRelTo(rf),
                       skyGain(g, rf, sun, camera, localBody,
                               ship ? com : camera->GetPos()));
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
    }

    const bool haze = g.draw_haze && !g.args.no_haze;
    if(g.world_drawing == true) {
        /* --pad-shadow-log (#1479): the lit value a pad's shader gets, and whether this
           frame paid for the march or reused it -- the thing #1457 changed and nothing
           else could see. lit= because the uniform named `shadow` reads 1 = SUNLIT. */
        const bool padLog = g.args.pad_shadow_log
                          && simWorld().logDue(kGatePadShadow, g.logClockMs(), 200);
        // one per home body; StaticBuilding::Draw culls itself off-body
        for(auto *b : planets) {
            for(auto *p : b->pads) {
                p->Draw(camera, localBody, rf, haze, simWorld().time);
                if(padLog && p->parent == localBody) { printPadShadow(g, *p); }
            }
        }
        /* One frame duration, shared by every drawn disc (#1619): a turn off the SIM clock
           strobes at warp (#1612), and a paused world has nothing to animate. */
        const double frame_dt = (simWorld().time_accel == 0) ? 0.0
                              : g.smoothingDt(g.prop_spin_last_ms);
        // Ships in another frame are transformed into the render frame by
        // Vehicle::Draw. The vehicles are one list; a ship's frame is its own.
        for(auto *s : simWorld().vehicles) {
            s->Draw(camera, rf, frame_dt, haze, simWorld().time);
        }
    }

    /* --pose-jitter: is the DRAWN relative pose quantized to the logic tick? The ship is
       pinned at renderOrigin, so the drawn offset is the COM alone -- do NOT subtract
       frame->root_pos (universe-root axes: that measures the planet's orbital motion). A
       steady gap with ragged fdt is frame PACING (interpolation can't fix it). Wall time is
       steady_clock, not SDL_GetTicks (1 ms too coarse for 60 Hz). */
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
                   simWorld().time, 1000.0 * fdt, (int)simWorld().logic_ticks, simWorld().accumulator / simWorld().dt,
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
            planet->Draw(camera, sun, rf, !g.args.no_skirt, haze,
                         g.terrain_shadows, simWorld().time);
        }
    }

    /* Shells over the opaque bodies. Dome and deck are transparent, depth-write off, so draw
       order decides who blends on top: inside the shell the dome's exit wall is behind the deck
       (dome first); outside, its near wall is in front (deck first). Full reasoning #1765. */
    if(g.world_drawing == true) {
        for(auto&& planet : planets) {
            const bool under_here = underwater && planet == localBody;
            const bool dome_first = !under_here && planet->CameraInAtmosphere(camera);
            const auto draw_atmo = [&]() {
                if(!g.args.no_atmosphere && !under_here)
                    planet->DrawAtmosphere(camera, sun, rf);
            };
            if(!g.args.no_ocean) {
                planet->DrawOcean(camera, sun, rf, simWorld().time, haze);
            }
            if(dome_first) draw_atmo();
            if(!g.args.no_clouds && !under_here) {
                planet->DrawClouds(camera, sun, rf, simWorld().time);
            }
            if(!dome_first) draw_atmo();
            /* Rings last: the depth test is what hides the far arc behind the
               planet. That test is real now -- the scene target's float depth
               separates a planet from its ring at any range (#263). */
            if(!g.args.no_rings && !under_here) {
                planet->DrawRings(camera, sun, rf);
            }
        }
    }

    /* Orbital-plane overlay + reference circles. Both drop the view's TRANSLATION, so
       every ring is centred on the camera -- orientation rings, not lines at a fixed world
       place. --plane-log draws it (else the flag prints nothing). Drawn HERE -- after
       bodies/hulls, before every in-world marker/plume/gizmo -- depth test live, writes off
       (#1180): at the mesh's own radius a ring was the nearest thing on screen, so under
       GL_GEQUAL it painted across the world. Camera-centred => radius is PURE depth (a point
       and its multiple hit the same pixel), so scaling about the eye costs nothing on screen
       and only picks who wins the test; writes off => the rings hide nothing but still paint
       over the starfield. */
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
            g.lineshader->setUniform_mat4(Line2U::MVP, VP);
            // XZ plane (flat / orbital-equatorial reference): green
            g.lineshader->setUniform_vec4(Line2U::Color, glm::vec4(0, 1, 0, 0.5));
            g.ref_circle_xz->Draw(GL_LINE_LOOP);
            // XY plane (vertical / meridian reference): magenta
            g.lineshader->setUniform_vec4(Line2U::Color, glm::vec4(1, 0, 1, 0.5));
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
                /* engine_plume.obj units: half-width 2, strip spans z -1..-5 (a 1-unit
                   gap from the pivot). Start the strip AT THE BELL'S FACE (part radius
                   out along the ray, then close the mesh's own gap). */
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

    /* Nozzle-less RCS (the EVA suit, eva.cpp) gets the COM puff: from the COM along
       the armed ship-relative direction. The quad spans the exhaust direction and the
       camera axis LEAST aligned with it, keeping the flat strip screen-facing. */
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

    /* The docking ladder, called HERE because depth is still on -- the block below turns it
       off for the billboards, and a ladder painted through the target's hull would read as a
       hatch. The approach gates go beside it for the same reason (a gate seen through a hill
       should be hidden by it). */
    if(ship) { drawDockLadder(g); drawApproachGates(g); }

    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // Flight, transfer and docking markers are all ship-relative: drawn only
    // with a ship.
    if(ship) {
    g.front_indicator->pos = facing;
    /* The nose billboard needs no roll of its own: Billboard::Draw aligns the quad
       to the SCREEN basis, not the hull's. In the ground frame a rolled hull now
       looks rolled and the horizon stays level (#876). */
    g.front_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
    /* Prograde and the normal pair are the CONIC's: they read marker_vel (orbital
       velocity in this frame), not vel -- frame-relative velocity misses the ground's
       motion, putting the markers off the plane the overlay draws. Both pairs are gated
       on updateShipView's flags (#870): where |omega x r| vanishes the conic speed is
       residue (random heading) and normalize-of-zero is NaN into Billboard::Draw's matrix.
       Radial reads marker_radial_hat (orbit_pos lifted back), not pos: in a #850 bubble
       pos is the hull's offset from the building, pointing along the station. */
    if(view.prograde_ok) {
        g.prograde_indicator->pos = view.marker_vel;
        g.prograde_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
        g.retrograde_indicator->pos = - view.marker_vel;
        g.retrograde_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
    }
    if(view.radial_ok) {
        g.radial_in_indicator->pos = - view.marker_radial_hat;
        g.radial_in_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
        g.radial_out_indicator->pos = view.marker_radial_hat;
        g.radial_out_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
    }
    if(view.normal_ok) {
        /* The conic's own normal, unit and already lifted into this frame
           (updateShipView), so the flag above describes this very vector -- and this
           pair cannot disagree with the ring the overlay draws beside it. */
        g.normal_plus_indicator->pos = view.marker_h_hat;
        g.normal_plus_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
        g.normal_minus_indicator->pos = -view.marker_h_hat;
        g.normal_minus_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
    }
    /* Air-relative prograde/retrograde (#498): the direction the AIR sees the ship
       moving -- what the aero law and a pilot in it answer to. Only while there is air
       and a directional flow (on the pad or above the shell the conic pair is all). Both
       shown at once on purpose: green = where the ORBIT goes, yellow = where the ship
       pushes air. The overlay and normal pair stay the conic's. */
    if(view.air_dir_valid) {
        g.air_prograde_indicator->pos = view.air_dir;
        g.air_prograde_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
        g.air_retrograde_indicator->pos = -view.air_dir;
        g.air_retrograde_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
    }
    // Transfer burn direction (TARGET window, with "Compute transfer" on --
    // xfer.valid is what the planner clears when planning goes off).
    if(planner.xfer.valid && glm::length(planner.xfer.burn_dir) > 0.0) {
        g.burn_indicator->pos = planner.xfer.burn_dir;
        g.burn_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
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
    /* Target relative velocity: two markers (you-target / target-you). A BODY target
       gets neither (its relative state is the intercept the TARGET window prints; no
       direction at a planet worth burning against). A vessel, an orbital station, an
       armed docking port, and a GROUND row all do: the lift below takes the pad's own
       motion out of the rotating frame (co-rotation for a strip, wind for a platform),
       so the pair reads speed OVER the runway, not the planet turning under it. */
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
                g.relvel_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
                // target − you: the retrograde (X) icon
                g.relvel_retro_indicator->pos = relvel;
                g.relvel_retro_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
            }
            /* --relvel-log: the relative state the two markers are placed from, at the
               --orbit-interval gate -- INCLUDING samples where the markers were skipped
               (diff under 1e-9), because "drew nothing" is a fact worth seeing (a station
               target used to fail that way, silently, #873). tgt_v is the target's speed in
               the shared inertial frame; rel_spd is a closing speed, not a burn. Paint pass
               only: --no-paint prints nothing. */
            if(g.args.relvel_log
               && simWorld().logDue(kGateRelVel, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
                printf("[relvel] t=%.1fs target=\"%s\" kind=%s rel_spd=%.4f m/s "
                       "tgt_v=%.4f m/s rel=[%.4f %.4f %.4f]\n",
                       simWorld().time, rel_name, rel_kind, glm::length(relvel),
                       glm::length(tv), relvel.x, relvel.y, relvel.z);
                fflush(stdout);
            }
        }
    }
    /* And the target itself (#1145): the pair above answer "which way do I burn," this
       one "which way is the thing," so a selected target is visible in the world, not
       just as TARGET-window text. Drawn like every marker (Draw stands the quad at
       indicator_dist from the eye). Deliberately NOT gated on planner.xfer.valid -- a
       target with no solution yet is still the target. Depth is off for this block, so
       it shows through the world; for a body target that is not a courtesy (its centre is
       inside the body by construction). */
    if(xt != nullptr) {
        /* Draw takes a DIRECTION; a zero-length one normalizes to NaN and blanks the
           quad -- same defence the markers above run. Reachable when the hull parks at
           the station it selected (it is never one of its own target rows). */
        const glm::dvec3 eye2tgt = tgt_pt - camera->pos;
        const double dist = glm::length(eye2tgt);
        const bool placed = dist > 1e-9;
        if(placed) {
            g.target_indicator->pos = eye2tgt;
            g.target_indicator->Draw(camera, std::numbers::pi, g.indicator_dist);
        }
        /* --tgtmark-log: what the marker was actually GIVEN (this pass's frame, at the
           --orbit-interval gate). com = the target's point; r_f = its distance from the
           FOCUS body's centre (the authored number a case can hold it to); cam = the eye
           (lets a case test dir against com - cam); dist = eye-to-target (the marker's
           screen size is indifferent to it); dir = the normalized vector handed the
           billboard, dashed if the guard skipped the draw. drawn= is that guard's decision,
           not a GPU receipt. Paint pass only. */
        if(g.args.tgtmark_log
           && simWorld().logDue(kGateTgtMark, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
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
                   simWorld().time, xt->name, kindName(xt->kind()), tgt_pt.x, tgt_pt.y,
                   tgt_pt.z, glm::length(tstate.r), camera->pos.x, camera->pos.y,
                   camera->pos.z, dist, dirbuf, placed ? 1 : 0);
            fflush(stdout);
        }
    }
    }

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

/* The editor's state half: no LOD -- running it here would build ground collision
   around the build centre. The sim still coasts while you build. */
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
        simWorld().ship ? simWorld().ship->get_center_of_mass() : glm::dvec3(0.0);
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
        opts.roughness = bp.def->roughness;
        opts.metal = bp.def->metal;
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
                    DrawOpts po = go;
                    po.roughness = bp.def->roughness;
                    po.metal = bp.def->metal;
                    DrawModelAt(cam, m, g.partsshader, t, model, sunlight, 1.0f,
                                glm::dmat4(1.0), po);
                }
            }
        } else if(!g.vab.armed.empty()) {
            const PartDef *ad = g.parts.find(g.vab.armed);
            if(ad != nullptr) {
                Mesh *gm = get_mesh(std::string("res/") + ad->mesh);
                Texture *gt = get_texture(std::string("res/") + ad->texture);
                if(gm != nullptr && gt != nullptr) {
                    go.roughness = ad->roughness;
                    go.metal = ad->metal;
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

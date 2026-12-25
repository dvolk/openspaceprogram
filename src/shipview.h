// shipview.h -- the active ship's per-frame snapshot (ShipView), moved out of
// game.h so the kernel TU (tick.cpp) reads the snapshot without the Game header
// (#1787). Render.cpp writes it; the UI readouts and the transfer planner read it.
#pragma once

#include <glm/glm.hpp>

#include "orbit.h"     // OrbitElements, PlaneAngles, RefPlane
#include "siminput.h"  // TimeSeries

class Vehicle;

/* The active ship's per-frame state (render frame): render.cpp writes it, the UI
   readouts and the transfer planner read it. */
struct ShipView {
    /* Which ship this describes (nullptr = none). The imgui pass changes the
       active ship itself, so later windows read a stale snapshot; on a shipless
       boot it is never taken at all (#235). */
    Vehicle *ship = nullptr;
    // render-frame (ship->frame) state; an unfilled snapshot reads zeros
    glm::dvec3 pos = glm::dvec3(0.0);
    glm::dvec3 vel = glm::dvec3(0.0);
    // the surface frame (the body's rotating frame, when the ship is on one)
    glm::dvec3 surf_pos = glm::dvec3(0.0);
    glm::dvec3 surf_vel = glm::dvec3(0.0);
    // the orbit conic, in the ship's non-rotating (inertial) frame
    glm::dvec3 orbit_pos = glm::dvec3(0.0);
    glm::dvec3 orbit_vel = glm::dvec3(0.0);
    /* orbit_vel brought back into the ship's OWN frame: flight markers read
       this, not vel -- inside the rotating surface frame vel is ground-relative,
       missing the ground's own motion, which tilts the markers off the plane the
       orbital overlay draws. */
    glm::dvec3 marker_vel = glm::dvec3(0.0);
    /* Do that velocity and conic have a direction/plane at all (#870)? A hull
       parked where |omega x r| vanishes has contact-residue conics, and a zero
       vector would make glm::normalize answer NaN. Logs dash and markers go
       absent rather than print NaN -- same rule as air_dir_valid below. */
    bool prograde_ok = false;
    bool normal_ok = false;
    /* The conic's OWN normal (OrbitElements::h_hat) in this render frame: unit
       when normal_ok, zero when not. From the conic, not cross(pos, marker_vel),
       because a #850 building bubble measures pos from the BUILDING, where that
       cross product is large, non-zero and points at nothing. */
    glm::dvec3 marker_h_hat = glm::dvec3(0.0);
    /* Unit line from the FOCUS BODY to the hull, in this render frame, for the
       +/- radial pair. A #850 building bubble's origin is the BUILDING, so its
       pos is the hull's offset from it and inside one the pair points along the
       station (#892). radial_ok keeps the billboard off a zero vector. */
    glm::dvec3 marker_radial_hat = glm::dvec3(0.0);
    bool radial_ok = false;
    /* Velocity relative to the AIR, in this render frame (#498). marker_vel is
       the CONIC's, mostly GROUND motion in an atmosphere; this comes from the
       law the forces themselves use (Vehicle::airRelativeVel). air_dir_valid is
       the aero's flow floor plus "there is air": a jittery parked ship gets none. */
    glm::dvec3 air_vel = glm::dvec3(0.0);
    glm::dvec3 air_dir = glm::dvec3(0.0);
    bool air_dir_valid = false;
    OrbitElements o;
    // Inc/LAN/LPe measured in the plane the orbit map shows (Game::map.plane)
    // so the numbers describe the picture (#171); the 3D overlay draws THIS one.
    PlaneAngles plane;
    RefPlane ref_plane;
    // Transfer target's orbit normal about the same focus, same inertial frame
    // -- the map's "Target orbit" slot measures against it. Zero +
    // target_plane_ok false when no target is picked (or not in orbit), which
    // is also what uiRefPlane expects.
    glm::dvec3 target_h_hat = glm::dvec3(0.0);
    bool target_plane_ok = false;
    double distance = 0;  // |orbit_pos|
    double speed = 0;     // |orbit_vel|
    double mu = 0;        // the parent body's mu (the conic's)
    // attitude readouts (render frame)
    glm::dvec3 up = glm::dvec3(0.0);
    glm::dvec3 facing = glm::dvec3(0.0);
    glm::dvec3 facing_dir = glm::dvec3(0.0);
    glm::dvec3 vel_dir = glm::dvec3(0.0);
    // surface + orientation scalars (the SURFACE window)
    /* The altitude PAIR, computed once for every reader (SURFACE window,
       [surfinfo], flight recorder #674): one name per datum is the #626 lesson.
       alt_asl is above sea level and reads NEGATIVE where air is thickest
       (#245); alt_agl is above the ground actually under the hull. */
    double alt_asl = 0;
    double alt_agl = 0;
    double ver_speed = 0;
    double hor_speed2 = 0;
    /* Flight-path angle, rad, + = climbing (#675): orbit.h's flightPathAngle of
       this snapshot's conic -- what the ascent law steers, not what the ground
       sees. Exception to the "unfilled reads zeros" rule on purpose: a 0 here
       claims level flight, so states with no angle report none ([rec] dashes). */
    double flight_path = 0.0;
    double latitude = 0;
    double longitude = 0;
    double heading = 0;
    double pitch = 0;
    double roll = 0;
    // telemetry, sampled once per drawn frame
    TimeSeries energy_series;
    TimeSeries angmom_series;
};

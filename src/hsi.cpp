// hsi.cpp -- the game-side end of the heading-and-landing readout (#1243): resolve
// one building's pose law into an hsi::Runway and one hull's COM state into the same
// frame, then hand both to hsi::measure(), which is where the figures come from.
#include "hsi.h"

#include <glm/glm.hpp>

#include "buildingair.h"  // the balloon platform's pose + drift velocity, pure f(t)
#include "frame.h"
#include "terrain.h"      // StaticBuilding, TerrainBody::rot_frame
#include "vehicle.h"

namespace hsi {

Read situation(Vehicle *hull, const StaticBuilding *pad, double time) {
    Read r;
    if(hull == nullptr || pad == nullptr) { r.why = Read::NoTarget; return r; }
    /* An orbital building (a space dock) has a pose law but no local horizon: its
       approach is two conics and a capture gate, which is Vehicle::dockSituation's
       question, not this one. Saying so beats drawing a runway frame out of a body
       it is not standing on. */
    if(pad->orbital) { r.why = Read::Orbital; return r; }
    if(hull->m_parent != pad->parent) { r.why = Read::OtherBody; return r; }

    Runway rw;
    rw.funnel = pad->hasFlag("RUNWAY");
    /* The site says how far its deck runs; a strip's origin is its middle, so half of
       that is how far the threshold sits from where height_m stands (#1246). */
    rw.half = pad->length_m * 0.5;
    if(pad->air) {
        /* The deck rides the wind, so the strip moves in the rotating frame. poseAt/
           stateAt are pure f(clock) (buildingair.h), so this is the same pose the
           collider and the frame node carry, not an approximation of it. Columns:
           [east|north|up] spun by heading, so +X is the deck's long axis and +Z its up. */
        const buildingair::State st = buildingair::stateAt(
            pad->airR, pad->airLat, pad->airLon0, pad->airDriftRate,
            pad->airHeading, time);
        rw.origin = st.pos;
        rw.vel = st.vel;
        rw.up = st.orient[2];
        rw.axis = st.orient[0];
    } else {
        /* A surface pad: static in the rotating frame, so the deck velocity stays 0 and
           the closing rate is the hull's own ground speed along the line of sight. */
        rw.origin = pad->origin();
        rw.up = glm::normalize(pad->dir);
        rw.axis = pad->poseOrient[0];
    }

    /* The hull state in the frame the strip stands in. comStateIn does the frame
       arithmetic including the spin term, which is what makes `closing` a ground-
       relative figure: a hull parked on a pad reads 0 rather than the 175 m/s Kerbin
       carries under it. */
    glm::dvec3 hp, hv;
    hull->comStateIn(pad->parent->rot_frame, hp, hv);
    return measure(rw, hp, hv);
}

}  // namespace hsi

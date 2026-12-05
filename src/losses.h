// losses.h -- what a burn SPENT, as opposed to what it did to the orbit (#675).
// An integral over a burn, not a tick reading, so no reader may recompute it; the
// arithmetic lives here once, in m/s. All four totals are dotted with the ORBITAL
// v_hat, so dv - steer - grav - drag is what the substep bought in speed.

#pragma once

#include <cmath>
#include <glm/glm.hpp>

#include "orbit.h"   // conicSpeedOk: the same floor the conic readouts already ask

struct AscentLosses {
    double dv = 0.0;      // m/s of thrust impulse the tanks paid for
    double grav = 0.0;    // m/s spent holding up
    double drag = 0.0;    // m/s the air took along the velocity line
    double steer = 0.0;   // m/s thrown away by pointing off the velocity line
    double burn_s = 0.0;  // s of burning these totals cover
    /* Which burn is being flown now, counting up from 0. The totals are
       cumulative since the hull existed, so a reader splits them by differencing
       across a boundary. */
    int burns = 0;
    bool lit = false;     // the last substep had thrust (the rising edge's memory)

    bool burning() const { return lit; }
};

/* One substep of one hull: `m` the mass the integrator is accelerating, `h` its
   duration, the three forces what the physics pass applied. They are all dotted
   with the same v_hat, so a shared rotation of the whole set cancels. A railed
   hull is not stepped and so is not billed -- the known rails gap, same as drag. */
inline void lossStep(AscentLosses &L, const glm::dvec3 &vel, double m, double h,
                     const glm::dvec3 &fThrust, const glm::dvec3 &fGrav,
                     const glm::dvec3 &fAero) {
    const double fMag = glm::length(fThrust);
    if(!(m > 0.0) || !(h > 0.0)) { return; }
    if(!(fMag > 0.0)) { L.lit = false; return; }
    if(!L.lit) { L.lit = true; L.burns++; }

    const double speed = glm::length(vel);
    const double inv_m_h = h / m;
    L.dv += fMag * inv_m_h;
    L.burn_s += h;
    /* Below a floor there is no velocity line to score against, so the substep
       charges its impulse and nothing else. The floor is orbit.h's conicSpeedOk,
       sized to the contact integrator's residue: it is exactly the noise that
       would otherwise decide the sign here. */
    if(!conicSpeedOk(speed)) { return; }
    const glm::dvec3 vhat = vel * (1.0 / speed);
    L.steer += (fMag - glm::dot(fThrust, vhat)) * inv_m_h;
    L.grav += -glm::dot(fGrav, vhat) * inv_m_h;
    L.drag += -glm::dot(fAero, vhat) * inv_m_h;
}

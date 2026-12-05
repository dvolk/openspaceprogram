#pragma once

// gimbal.h -- the engine-gimbal (TVC) law as pure math (glm only), so tests can
// pin it without the render/physics chain. A universal joint swings the thrust
// vector off the part's authored +Z: pitch about local X, then yaw about local Y
// (the OUTER ring). Every engine aims at ONE shared lateral in the root frame so
// rings ADD authority instead of rolling (pinned in tests/test_gimbal.cpp); the
// ship is torqued by the deviation force at the engine's COM offset.

#include <cmath>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

/* The part's pose SWUNG by its gimbal angles -- the same q gimbalDir applies,
   so anything drawing the engine swings with the thrust vector. */
inline glm::dmat3 gimbalRot(const glm::dmat3 &partRot, double pitch, double yaw) {
    if(pitch == 0.0 && yaw == 0.0) { return partRot; }
    const glm::dquat q = glm::angleAxis(yaw, partRot[1])
                       * glm::angleAxis(pitch, partRot[0]);
    return glm::mat3_cast(q) * partRot;
}

/* The gimballed thrust direction (unit) in WORLD axes: the part's authored +Z
   rotated by `pitch` about its local X, then `yaw` about its local Y (rad). */
inline glm::dvec3 gimbalDir(const glm::dmat3 &partRot, double pitch, double yaw) {
    return gimbalRot(partRot, pitch, yaw)[2];
}

/* One actuator step: move each angle toward its target at <= rate * h (rad,
   rad/s, s); exact arrival when close, no overshoot. The caller keeps the angles
   inside +/-gimbal_max by aiming at targets inside it. */
inline void gimbalStep(double cur[2], const double target[2], double rate, double h) {
    const double max_step = rate * h;
    for(int i = 0; i < 2; i++) {
        const double d = target[i] - cur[i];
        cur[i] += (std::fabs(d) <= max_step) ? d : (d > 0.0 ? max_step : -max_step);
    }
}

/* The actuator angles aiming this engine's thrust at a SHARED lateral offset
   `lateral` (world axes, rad): project it onto the engine's gimbal plane. To
   first order the achieved deviation is that projection, so every engine on the
   ship pushes the SAME way instead of around its own ring. */
inline void gimbalTargets(const glm::dmat3 &partRot, const glm::dvec3 &lateral,
                          double out[2]) {
    out[0] = -glm::dot(lateral, partRot[1]);   // pitch: deviates along -local Y
    out[1] =  glm::dot(lateral, partRot[0]);   // yaw:   deviates along +local X
}

/* Split one commanded attitude torque between wheels and TVC: roll about `shipZ`
   is wheels-only (a lateral deviation can never produce it); transverse goes to
   TVC FIRST, up to `tvcMax` N m, mapped by heffMag = Sum(T_i*|h_i|) into `lat`.
   The remainder goes to `tauWheels` WHOLE, never clamped -- actuatorSolve bounds it. */
inline void tvcSplit(const glm::dvec3 &tauCmd, const glm::dvec3 &shipZ,
                     double tvcMax, double heffMag,
                     glm::dvec3 &tauWheels, glm::dvec3 &lat) {
    const bool tvcLive = (tvcMax > 0.0 && heffMag > 0.0);
    const glm::dvec3 tauP = tauCmd - shipZ * glm::dot(tauCmd, shipZ);
    const double tp = glm::length(tauP);
    const double tvcTake = (tvcLive && tp < tvcMax) ? tp : (tvcLive ? tvcMax : 0.0);
    /* Engines below the COM: torque of a lateral L is -heffMag * (shipZ x L), so
       the L producing tauP is shipZ x tauP. */
    lat = (tp > 0.0 && tvcLive)
        ? glm::cross(shipZ, tauP) * (tvcTake / (tp * heffMag))
        : glm::dvec3(0.0);
    tauWheels = tauCmd - (tp > 0.0 ? tauP * (tvcTake / tp) : glm::dvec3(0.0));
}

/* The attitude-authority term of a gimballed engine: the torque its thrust
   would produce at lever `rel` (from the COM). */
inline glm::dvec3 gimbalTorque(const glm::dvec3 &rel, double thrust,
                               const glm::dvec3 &dir) {
    return glm::cross(rel, dir * thrust);
}

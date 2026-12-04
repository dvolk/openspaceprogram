#include "camera.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numbers>

// One fov range everywhere: --fov, the Settings slider and settings.json all
// use [10,120]. Outside (0,180)deg tan(fov/2) goes negative and that sign
// lands on the projection AND the frustum half-angles, so every cull test
// rejects: the world renders empty and nothing reports an error.
static float clampFovRad(float fov) {
    const float deg = (float)std::numbers::pi / 180.0f;
    if(!std::isfinite(fov)) {
        // std::clamp passes NaN straight through -- the same silent empty world.
        return 60.0f * deg;
    }
    return std::clamp(fov, 10.0f * deg, 120.0f * deg);
}

// Reverse-Z infinite-far perspective (1.0 near -> 0.0 far). Pairs with
// glClipControl(GL_ZERO_TO_ONE) / glDepthFunc(GL_GEQUAL) in display.cpp.
static glm::mat4 reverseZInfinitePerspective(float fov, float aspect, float zNear) {
    const float t = 1.0f / std::tan(fov * 0.5f);
    const float x = t / aspect;   // vertical fov
    const float y = t;
    return glm::mat4(
        x,    0.0f, 0.0f, 0.0f,    // col 0
        0.0f, y,    0.0f, 0.0f,    // col 1
        0.0f, 0.0f, 0.0f, -1.0f,   // col 2: clip.z = zNear
        0.0f, 0.0f, zNear, 0.0f);  // col 3: clip.w = -view.z
}

// Reverse-Z ortho for the same GL state: depth(z) = (farZ + z) / (farZ -
// nearZ) reads 1 at z = -nearZ and 0 at z = -farZ, so nothing downstream has
// to know which projection is live. clip.w stays 1 -- no perspective divide.
static glm::mat4 reverseZOrtho(float halfH, float aspect, float nearZ, float farZ) {
    const float halfW = halfH * aspect;
    const float span = farZ - nearZ;
    return glm::mat4(
        1.0f / halfW, 0.0f,         0.0f,        0.0f,
        0.0f,         1.0f / halfH, 0.0f,        0.0f,
        0.0f,         0.0f,         1.0f / span, 0.0f,
        0.0f,         0.0f,         farZ / span, 1.0f);
}

// fov is VERTICAL; the horizontal half-angle comes from fov*aspect.
void Camera::computeFrustumAngles() {
    if(ortho) {
        // An ortho frame's walls are parallel to the view axis, which the
        // draw pass' side-plane test cannot describe. sin=1, cos=0 leaves it
        // as "in front of the camera": never culls what should draw, only
        // spends CPU.
        frustumSinX = frustumSinY = 1.0;
        frustumCosX = frustumCosY = 0.0;
        return;
    }
    const double hy = (double)fov * 0.5;
    // tan(horizontal half) = tan(vertical half) * aspect.
    const double hx = std::atan(std::tan(hy) * (double)aspect);
    frustumSinY = std::sin(hy); frustumCosY = std::cos(hy);
    frustumSinX = std::sin(hx); frustumCosX = std::cos(hx);
}

void Camera::rebuildProjection() {
    if(ortho) {
        projection = reverseZOrtho((float)orthoHalfH, aspect,
                                   (float)orthoNear, (float)orthoFar);
    } else {
        projection = reverseZInfinitePerspective(fov, aspect, zNear);
    }
    computeFrustumAngles();
}

void Camera::setOrtho(bool on, double halfH, double nearZ, double farZ) {
    // A non-positive half-height collapses the frame onto the view axis; an
    // inverted depth window puts the subject outside [0,1] where GL_GEQUAL
    // erases it. Arithmetic errors, not recoverable states: assert.
    assert(std::isfinite(halfH) && halfH > 0.0);
    assert(std::isfinite(nearZ) && std::isfinite(farZ));
    assert(nearZ > 0.0 && farZ > nearZ);
    ortho = on;
    orthoHalfH = halfH;
    orthoNear = nearZ;
    orthoFar = farZ;
    rebuildProjection();
}

void Camera::zoomOrtho(double factor) {
    if(!ortho) { return; }
    assert(std::isfinite(factor) && factor > 0.0);
    // Clamped both ends: below the clamp the parts' own triangles read coarser
    // than the pixels; past it the whole world fits at one metre per pixel.
    orthoHalfH = std::clamp(orthoHalfH * factor, 0.25, 5.0e4);
    rebuildProjection();
}

double Camera::fitHalfHeight(double radius) const {
    // halfW = halfH * aspect, so the binding axis is the narrower one.
    assert(radius > 0.0);
    return radius / std::min(1.0, (double)aspect);
}

double Camera::fitDistance(double radius) const {
    // The sphere fits when sin(hmin) = radius / distance. A member, not a free
    // function: the fit must follow the fov slider.
    assert(radius > 0.0);
    const double hy = (double)fov * 0.5;
    const double hx = std::atan(std::tan(hy) * (double)aspect);
    const double hmin = std::min(hx, hy);
    assert(hmin > 0.0);   // clampFovRad() holds fov inside [10,120]deg
    return radius / std::sin(hmin);
}

void Camera::setAspect(float _aspect) {
    // setFov() rebuilds from the members, so a stale aspect here would snap
    // the horizontal fov back to its launch value.
    this->aspect = _aspect;
    rebuildProjection();
}

void Camera::setViewport(int w, int h) {
    this->viewport_w = w;
    this->viewport_h = h;
}

void Camera::setFov(float _fov) {
    this->fov = clampFovRad(_fov);
    rebuildProjection();
}

const glm::dvec3& Camera::GetPos() const {
    return pos;
}

const glm::dvec3& Camera::GetForward() const {
    return forward;
}

const glm::mat4 &Camera::GetProjection() const {
    return projection;
}

const glm::dmat4 &Camera::GetView() const {
    return view;
}

Camera::Camera(const glm::dvec3& focusPos, float fov, float aspect, float zNear, float zFar)
    : fov(clampFovRad(fov)), aspect(aspect), zNear(zNear), zFar(zFar) {
    // Uses the clamped member, not the parameter (which shadows it).
    rebuildProjection();
    // Seed pos/forward/up so a reader before the first ComputeView() gets
    // sensible values.
    this->mode = CAM_ORBIT;
    this->focusPoint = focusPos;
    this->distance = 10;
    this->pos = focusPoint + glm::dvec3(distance, 0, 0);
    this->forward = glm::normalize(focusPoint - pos);
    this->up = glm::dvec3(0, 0, 1);   // ref up (ref is identity at spawn)
    this->view = glm::translate(pos);
}

double Camera::orbitHiStop() const {
    // kPitchLimit FIRST: a NaN stop then picks the limit instead of poisoning
    // both comparisons and opening the turntable (same trap as clampFovRad).
    return std::min(kPitchLimit, downLimit);
}

double Camera::orbitLoStop() const {
    // Mirror of orbitHiStop(), same NaN ordering.
    return -std::min(kPitchLimit, upLimit);
}

void Camera::clampOrbitPitch() {
    const double hi = orbitHiStop();
    const double lo = orbitLoStop();
    if (orbitPitch > hi) { orbitPitch = hi; }
    if (orbitPitch < lo) { orbitPitch = lo; }
}

double Camera::panPxPerRad() const {
    // The screen's own px-per-radian at the focus, so a drag carries the
    // subject with the cursor. Same identity as terragen.h's lodPxPerRad.
    // First order by construction: at fov 60's frame edge the subject is ~9%
    // eager, in the noise for a drag.
    const double h = (double)std::max(1, viewport_h);
    return h * 0.5 / std::tan((double)fov * 0.5);
}

void Camera::clampPan() {
    // Pitch first (its stop is the vertical half-angle, read straight back),
    // then yaw scaled by cos(panPitch): yaw applies to an already-tilted look
    // line, so clamping to the raw horizontal half-angle pushes the subject
    // past the side edge. Both stops are under 90 deg, so the focus can never
    // end up behind the camera -- no radius guard needed.
    const double limY = panLimitY();
    panPitch = std::clamp(panPitch, -limY, limY);
    const double limX = std::atan(std::tan(panLimitX()) * std::cos(panPitch));
    panYaw = std::clamp(panYaw, -limX, limX);
}

void Camera::PanPx(double dxPx, double dyPx) {
    if (mode != CAM_ORBIT) { return; }
    const double k = 1.0 / panPxPerRad();
    panYaw += dxPx * k;
    panPitch += dyPx * k;
    clampPan();
}

void Camera::resetPan() {
    // Mode-agnostic on purpose: zeroing in Free/First stops framing built
    // before a free-cam excursion reappearing on the turntable.
    panYaw = 0.0;
    panPitch = 0.0;
}

void Camera::setSubject(const glm::dvec3& p) {
    // A NEW subject starts centred again (#919); Follow() keeps the framing
    // when re-aiming at the SAME one.
    resetPan();
    Follow(p);
}

glm::dvec3 Camera::orbitOffset() const {
    const double cp = std::cos(orbitPitch), sp = std::sin(orbitPitch);
    const double cy = std::cos(orbitYaw),   sy = std::sin(orbitYaw);
    return glm::dvec3(cp * cy, cp * sy, -sp);
}

void Camera::ComputeView() {
    if (mode == CAM_ORBIT) {
        // The caller's stop and fov may have moved since the last drag (#876):
        // enforce here rather than leaving the view underground until a pan.
        clampOrbitPitch();
        clampPan();
        const glm::dvec3 off = ref * orbitOffset() * distance;
        pos = focusPoint + off;
        const glm::dvec3 refUp = ref * glm::dvec3(0, 0, 1);
        glm::dvec3 dir = -off;
        if (panYaw != 0.0 || panPitch != 0.0) {
            // Rotate the look direction in the UN-PANNED view basis: pitch
            // about its right first, then yaw about its up. Positive panYaw
            // puts the subject right, panPitch down -- the image follows the
            // cursor. Rotating the aim, not focusPoint, keeps every
            // position-based clamp valid (#876, #919).
            const glm::dvec3 f0 = glm::normalize(dir);
            // |cross(f0, refUp)| = cos(orbitPitch) and clampOrbitPitch() keeps
            // it under 87 deg, so the squared length never drops below
            // cos^2(1.52) = 2.6e-3. A silent fallback would only hide a broken
            // pitch clamp.
            glm::dvec3 viewRight = glm::cross(f0, refUp);
            assert(glm::dot(viewRight, viewRight) > 1e-3);
            viewRight = glm::normalize(viewRight);
            const glm::dvec3 viewUp = glm::cross(viewRight, f0);
            dir = glm::dmat3(glm::rotate(panYaw, viewUp))
                * (glm::dmat3(glm::rotate(panPitch, viewRight)) * f0);
        }
        forward = glm::normalize(dir);
        // Guard the degenerate projection at the pole (Pitch clamps away
        // from it, but be safe).
        glm::dvec3 up = refUp - forward * glm::dot(refUp, forward);
        if (glm::dot(up, up) < 1e-12) {
            up = (std::abs(forward.y) < 0.99) ? glm::dvec3(0, 1, 0) : glm::dvec3(1, 0, 0);
            up = up - forward * glm::dot(up, forward);
        }
        // Precision: (focus - renderOrigin) + off, not (focus+off) -
        // renderOrigin -- the latter rounds on the absolute ULP grid and
        // jitters the view at extreme ranges.
        buildView(-forward, up, (focusPoint - renderOrigin) + off);
        return;
    }
    // Free / First: pos is primary; up is the stored free-camera up.
    buildView(-forward, up, pos - renderOrigin);
}

void Camera::buildView(const glm::dvec3& zAxis, const glm::dvec3& upHintIn, const glm::dvec3& cam) {
    // Hand-built instead of glm::lookAt: lookAt's cross(up, z) goes to zero
    // (normalize -> NaN) when looking along the up. Swap in a safe up only
    // in that degenerate case.
    glm::dvec3 upHint = glm::normalize(upHintIn);
    if (glm::abs(glm::dot(upHint, zAxis)) > 0.9999) {
        upHint = (std::abs(zAxis.y) < 0.99) ? glm::dvec3(0, 1, 0) : glm::dvec3(1, 0, 0);
    }
    const glm::dvec3 xAxis = glm::normalize(glm::cross(upHint, zAxis));
    const glm::dvec3 yAxis = glm::cross(zAxis, xAxis);
    up = yAxis;     // keep the stored basis orthonormal
    right = xAxis;  // free-mode basis axis (harmless in Orbit mode)

    // View translation in the render frame (origin = renderOrigin).
    glm::dmat4 m;
    m[0] = glm::dvec4(xAxis.x, yAxis.x, zAxis.x, 0.0);
    m[1] = glm::dvec4(xAxis.y, yAxis.y, zAxis.y, 0.0);
    m[2] = glm::dvec4(xAxis.z, yAxis.z, zAxis.z, 0.0);
    m[3] = glm::dvec4(-glm::dot(xAxis, cam),
                       -glm::dot(yAxis, cam),
                       -glm::dot(zAxis, cam), 1.0);
    view = m;
}

void Camera::toFree() {
    if (mode == CAM_FREE) { return; }
    right = glm::normalize(glm::cross(forward, up));
    mode = CAM_FREE;
}

void Camera::toOrbit(const glm::dvec3& focus) {
    if (mode == CAM_ORBIT) { Follow(focus); return; }
    focusPoint = focus;
    // Free -> orbit: the orbit radius is the flier's current standoff.
    // First -> orbit: keep the parked radius/angles -- C must return the
    // framing the cockpit view interrupted.
    if (mode == CAM_FREE) {
        double dist = glm::length(pos - focus);
        if (dist < 10.0) { dist = 10.0; }
        distance = dist;
    }
    mode = CAM_ORBIT;
}

void Camera::toFirst() {
    mode = CAM_FIRST;   // pose is re-derived from the ship every frame
}

void Camera::Follow(const glm::dvec3& p) {
    if (mode != CAM_ORBIT) { return; }
    focusPoint = p;
}

void Camera::wheel(double amt) {
    if(ortho && mode == CAM_FREE) {
        // A fitted orthographic view has no distance to pull in, so the wheel
        // shrinks the box around the subject instead. Same step and sign as
        // the orbit zoom: scroll up = closer.
        zoomOrtho(std::exp(-amt * 0.25));
        return;
    }
    if (mode != CAM_ORBIT) { return; }
    // Proportional zoom, clamped so the camera can never cross the focus.
    distance *= std::exp(-amt * 0.25);
    if (distance < 2.0) { distance = 2.0; }
    if (distance > 1e9) { distance = 1e9; }
}

void Camera::MoveForward(double amt) {
    if (mode != CAM_FREE) { return; }
    pos += forward * amt;
}

void Camera::MoveRight(double amt) {
    if (mode != CAM_FREE) { return; }
    pos += right * amt;
}

void Camera::MoveUp(double amt) {
    if (mode != CAM_FREE) { return; }
    pos += up * amt;
}

void Camera::Pitch(double angle) {
    if (mode == CAM_ORBIT) {
        // The +side stop is the caller's (the deck while ground-locked, #876);
        // the -side is the pole where up vanishes.
        orbitPitch += angle;
        clampOrbitPitch();
    } else if (mode == CAM_FREE) {
        const glm::dmat3 rot = glm::dmat3(glm::rotate(angle, right));
        forward = rot * forward;
        up = rot * up;
    }
}

void Camera::RotateY(double angle) {
    if (mode == CAM_ORBIT) {
        // Yaw the turntable around the ref up.
        orbitYaw += angle;
    } else if (mode == CAM_FREE) {
        const glm::dmat3 rot = glm::dmat3(glm::rotate(angle, up));
        forward = rot * forward;
        right = rot * right;
    }
}

void Camera::Roll(double angle) {
    if (mode != CAM_FREE) { return; }
    const glm::dmat3 rot = glm::dmat3(glm::rotate(angle, forward));
    up = rot * up;
    right = rot * right;
}

void Camera::setFreePose(const glm::dvec3& p, const glm::dvec3& fwd, const glm::dvec3& upv) {
    this->pos = p;
    this->forward = glm::normalize(fwd);
    this->up = glm::normalize(upv - this->forward * glm::dot(this->forward, upv));
    this->right = glm::normalize(glm::cross(this->forward, this->up));
    this->mode = CAM_FREE;
    this->ComputeView();
}

#pragma once

#define GLM_ENABLE_EXPERIMENTAL

#include <cmath>

#include <glm/glm.hpp>
#include <glm/gtx/transform.hpp>

// Orbit: fixed offset from a focus. Free: 6DOF. First: rigid eye on the ship.
enum CameraMode { CAM_ORBIT, CAM_FREE, CAM_FIRST };

/* North-up tangent turntable basis, z = up, columns [back, right, up]. The
   azimuth anchor is a WORLD axis (a hull in the sky has no heading to anchor
   to); it flips where the vertical crosses Y (|up.y| > 0.9), #850's EVA shape. */
inline glm::dmat3 tangentRef(const glm::dvec3 &up) {
    const glm::dvec3 ref_dir = (std::fabs(up.y) > 0.9)
        ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
    const glm::dvec3 right = glm::normalize(ref_dir - up * glm::dot(ref_dir, up));
    return glm::dmat3(glm::cross(right, up), right, up);
}

class Camera {
public:
    CameraMode mode = CAM_ORBIT;

    glm::dmat4 view = glm::dmat4(1.0);
    glm::mat4 projection = glm::mat4(1.0);
    glm::dvec3 pos;
    glm::dvec3 forward;
    glm::dvec3 up;
    float fov, aspect, zNear, zFar;
    int viewport_w = 1;   // window size [px], setViewport() on resize
    int viewport_h = 1;   // terrain LOD reads it (GeoPatch::Update)

    // Cull in view space: zv*sin - |xv|*cos >= -r. No far plane (reverse-Z
    // infinite-far, camera.cpp).
    double frustumSinX = 1.0, frustumCosX = 0.0;
    double frustumSinY = 1.0, frustumCosY = 0.0;

    // Float32 MVP cast quantizes ship-relative numbers; geometry drawn against
    // this origin shifts by -renderOrigin.
    glm::dvec3 renderOrigin = glm::dvec3(0.0);

    // pos = focus + ref * offset(yaw, pitch) * distance; `ref` is set per frame.
    // A body focus's ref is the EQUATORIAL frame: up is the spin axis, not
    // local +Z (#1301). Up is ref up projected off the view.
    glm::dvec3 focusPoint;
    glm::dmat3 ref = glm::dmat3(1.0);
    double distance = 10.0;
    double orbitYaw = 0.0;     // ref-frame azimuth, rad (0 = ref x)
    double orbitPitch = 0.0;   // ref-frame elevation, rad (clamped near pole)

    // Pitch clamp from ref's plane, rad (~87 deg); #876's cam-log reports it.
    static constexpr double kPitchLimit = 1.52;

    // Body-focus backdrop band, rad (~20 deg): keep the pole up (#1301).
    static constexpr double kBackdropPitchBand = 0.35;

    // RMB drag px per radian; PanPx() uses panPxPerRad() on purpose (#919).
    static constexpr double kCamOrbitPx = 200.0;

    // How far below ref's plane the camera may go. ComputeView() enforces it,
    // so a stop that moves under a held pitch pulls the view back (#876).
    double downLimit = kPitchLimit;

    // How far above ref's plane; a backdrop narrows both stops. refreshVab
    // resets both so a stop cannot leak to the next focus.
    double upLimit = kPitchLimit;

    // Aim offset: rotates the LOOK off the focus line while the position stays,
    // holding the subject's pixel offset (#919). clampPan() clamps it; MMB
    // drags it, a tap zeros it.
    double panYaw = 0.0, panPitch = 0.0;

    // Half-angles the look line may rotate before the focus leaves the frame;
    // aspect is live, so ComputeView() re-clamps every frame.
    double panLimitY() const { return (double)fov * 0.5; }
    double panLimitX() const { return std::atan(std::tan((double)fov * 0.5) * (double)aspect); }

    // Orthographic box at the subject: perspective makes the near half of a top
    // view measurably wider. Pairs with fitHalfHeight() and the depth window
    // below (no infinite far). Culling widens the side planes to the front
    // half-space.
    bool ortho = false;
    double orthoHalfH = 20.0;   // half-height at the subject [m]
    double orthoNear = 0.05;    // depth window around the subject [m]
    double orthoFar = 1000.0;

    // A half-height without a depth window is a clipped subject.
    void setOrtho(bool on, double halfH, double nearZ, double farZ);

    // Distance cannot resize an ortho subject; the wheel comes through here.
    void zoomOrtho(double factor);

    // Both keep the SHORTER screen axis whole: ortho answers half-height,
    // perspective distance.
    double fitHalfHeight(double radius) const;
    double fitDistance(double radius) const;

    // Free-mode state. pos is PRIMARY; right is derived each ComputeView().
    glm::dvec3 right;

    Camera(const glm::dvec3& focusPos, float fov, float aspect, float zNear, float zFar);

    void ComputeView();

    // toFree keeps the live pose; toFirst leaves it (the caller re-poses each
    // frame); toOrbit re-derives distance from Free but restores the parked
    // turntable from First (C is a true toggle).
    void toFree();
    void toOrbit(const glm::dvec3& focus);
    void toFirst();

    // Free flight: move along local axes (no-op in Orbit).
    void MoveForward(double amt);
    void MoveRight(double amt);
    void MoveUp(double amt);

    // Orbit: point at a new focus (no-op in Free).
    void Follow(const glm::dvec3& p);
    // A different subject drops the aim offset (#919); Follow() re-aims at the
    // same one and keeps the framing.
    void setSubject(const glm::dvec3& p);
    // Orbit zoom, clamped so it can never cross the focus (no-op in Free).
    void wheel(double amt);

    // No-op in First: the view is locked to the ship axis.
    void Pitch(double angle);
    void RotateY(double angle);
    void Roll(double angle);

    // Aim offset in screen px (Orbit only). Dragging right puts the subject right.
    void PanPx(double dxPx, double dyPx);
    void resetPan();

    void setAspect(float _aspect);
    void setViewport(int w, int h);
    void setFov(float _fov);
    // Live +side stop, what #876's cam-log prints as hi=.
    double orbitHiStop() const;
    // Live -side stop, rad (negative); ordering is a NaN trap, see orbitLoStop().
    double orbitLoStop() const;
    const glm::dvec3& GetPos() const;
    const glm::dvec3& GetRenderOrigin() const { return renderOrigin; }
    const glm::dvec3& GetForward() const;
    // By reference: the cull and per-leaf MVP call these once per node.
    const glm::mat4 &GetProjection() const;
    const glm::dmat4 &GetView() const;

    // Enter Free at an explicit pose (--free-cam-*); orthogonalises up against
    // forward, then recomputes the view.
    void setFreePose(const glm::dvec3& p, const glm::dvec3& fwd, const glm::dvec3& up);
    /* --free-cam-llh names a place, and a place needs the body transform, which
       only the paint pass has. main.cpp sets this; the paint pass resolves it on
       its first frame, before the LOD pass reads the camera, then clears it. */
    bool free_cam_llh_pending = false;

private:
    // Unit focus->camera offset; pitch positive toward ref -z.
    glm::dvec3 orbitOffset() const;

    // Called by Pitch() and ComputeView(), so a moved stop cannot leave the
    // view outside it.
    void clampOrbitPitch();

    // Frame-edge stops then the composed circle; called by PanPx() and
    // ComputeView(), so an fov change or resize cannot hide the pan.
    void clampPan();

    // The screen's px-per-radian at the focus, so an MMB drag carries the
    // subject with the cursor (#919).
    double panPxPerRad() const;

    // Call whenever the projection is rebuilt.
    void computeFrustumAngles();

    // Every fov/aspect/ortho change goes through this, so the projection and
    // the cull angles cannot disagree.
    void rebuildProjection();

    // Shared view construction (NaN-safe when looking along up); cam is in the
    // render frame.
    void buildView(const glm::dvec3& zAxis, const glm::dvec3& upHint, const glm::dvec3& cam);
};

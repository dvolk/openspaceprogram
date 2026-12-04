#pragma once

#define GLM_ENABLE_EXPERIMENTAL

#include <glm/glm.hpp>
#include <glm/gtx/transform.hpp>

// Orbit: fixed offset from a focus. Free: full 6DOF. First: rigid eye on the
// ship's controller (pose set each frame). `mode` picks which state set is live.
enum CameraMode { CAM_ORBIT, CAM_FREE, CAM_FIRST };

class Camera {
public:
    CameraMode mode = CAM_ORBIT;

    glm::dmat4 view = glm::dmat4(1.0);
    glm::mat4 projection = glm::mat4(1.0);
    glm::dvec3 pos;
    glm::dvec3 forward;
    glm::dvec3 up;
    float fov, aspect, zNear, zFar;
    int viewport_w = 1;   // window size [px]; setViewport() on create/resize
    int viewport_h = 1;   // used for screen-space terrain LOD (GeoPatch::Update)

    // Frustum half-angle sines/cosines, rebuilt whenever the projection is.
    // Cull in view space (zv = depth ahead): inside a side plane iff
    // zv*frustumSinX - fabs(xv)*frustumCosX >= 0 (same for Y); a sphere of
    // radius r survives iff that quantity >= -r. No far plane: reverse-Z
    // infinite-far (camera.cpp).
    double frustumSinX = 1.0, frustumCosX = 0.0;
    double frustumSinY = 1.0, frustumCosY = 0.0;

    // Origin of the render frame in world coords (e.g. the ship's COM): the
    // float32 MVP cast quantizes ship-relative numbers. Geometry drawn against
    // it must be shifted by -renderOrigin.
    glm::dvec3 renderOrigin = glm::dvec3(0.0);

    // pos = focus + ref * offset(yaw, pitch) * distance; `ref` is set by the
    // caller every frame. A body focus's ref is the EQUATORIAL frame -- its up
    // column is the spin axis, NOT local +Z (#1301). Up is the ref up projected
    // off the view; the orbit pole is clamped short of by Pitch().
    glm::dvec3 focusPoint;
    glm::dmat3 ref = glm::dmat3(1.0);
    double distance = 10.0;
    double orbitYaw = 0.0;     // ref-frame azimuth, rad (0 = ref x̂)
    double orbitPitch = 0.0;   // ref-frame elevation, rad (clamped near pole)

    // Pitch() limit from ref's plane, rad (~87 deg). Named so #876's --cam-log
    // can report whether the clamp is holding without restating the literal.
    static constexpr double kPitchLimit = 1.52;

    // Body-focus backdrop pitch band, rad (~20 deg): its ref is the equatorial
    // frame and the point is to keep the pole up, so the turntable must not run
    // to the poles (#1301).
    static constexpr double kBackdropPitchBand = 0.35;

    // RMB drag, px per radian of orbit. PanPx() converts its own drag at the
    // screen's scale instead (panPxPerRad()); the rates differ on purpose (#919).
    static constexpr double kCamOrbitPx = 200.0;

    // +side stop, rad: how far below ref's plane the camera may go (positive
    // orbitPitch rides toward ref -ẑ). ComputeView() ENFORCES it, not just
    // Pitch(), so a stop that moves under a held pitch pulls the view back
    // instead of leaving the turntable drawing underground (#876).
    double downLimit = kPitchLimit;

    // -side stop MAGNITUDE, rad: how far above ref's plane the camera may
    // climb. A backdrop narrows both stops to kBackdropPitchBand (#1301).
    // refreshVab resets both: a stop left over from one focus would hold the
    // next one somewhere unintended.
    double upLimit = kPitchLimit;

    // Aim offset, rad: rotates the LOOK direction off the focus line (pitch
    // about the un-panned right, then yaw about its up) while the position
    // stays put -- the subject holds its PIXEL offset while orbiting and
    // zooming, so this is framing, not a second camera (#919). Clamped to the
    // frame edge (clampPan()); MMB drags it, a tap zeros it.
    double panYaw = 0.0, panPitch = 0.0;

    // Frame half-angles: how far the look line may rotate before the focus
    // leaves the picture. aspect is live, so ComputeView() re-clamps every
    // frame; the yaw stop is scaled by cos(panPitch) in clampPan().
    double panLimitY() const { return (double)fov * 0.5; }
    double panLimitX() const { return std::atan(std::tan((double)fov * 0.5) * (double)aspect); }

    // ORTHOGRAPHIC: the frame is a box of world metres at the subject instead
    // of an angle. Reading an airframe wants this -- perspective makes the
    // near half of a top view measurably wider than the far half. Pairs with
    // fitHalfHeight() and the depth window below (ortho has no infinite far).
    // Culling still works: computeFrustumAngles() widens the side planes to
    // the whole half-space in front of the camera.
    bool ortho = false;
    double orthoHalfH = 20.0;   // half-height of the view box at the subject [m]
    double orthoNear = 0.05;    // depth window around the subject [m]
    double orthoFar = 1000.0;

    // Set ortho and the box in one call: a half-height without a depth window
    // is a clipped subject.
    void setOrtho(bool on, double halfH, double nearZ, double farZ);

    // Scale the ortho box about its centre -- under ortho the distance cannot
    // change a subject's size, so this is the only way the wheel means
    // "bigger". No-op unless ortho.
    void zoomOrtho(double factor);

    // Fit a sphere of `radius` in the frame: ortho answers with the box
    // half-height, perspective with the distance. Both keep the SHORTER
    // screen axis whole.
    double fitHalfHeight(double radius) const;
    double fitDistance(double radius) const;

    // Free-mode state. pos is PRIMARY; right is derived each ComputeView().
    glm::dvec3 right;

    // Construct in Orbit mode, focused on focusPos, 10 m out.
    Camera(const glm::dvec3& focusPos, float fov, float aspect, float zNear, float zFar);

    void ComputeView();

    // Mode transitions (C / Shift-C). toFree keeps the live pose; toFirst
    // leaves it alone (the caller re-poses it every frame). toOrbit re-derives
    // distance from the live pose out of Free but restores the parked
    // turntable state out of First (C is a true toggle).
    void toFree();
    void toOrbit(const glm::dvec3& focus);
    void toFirst();

    // Free flight: move along local axes (no-op in Orbit).
    void MoveForward(double amt);
    void MoveRight(double amt);
    void MoveUp(double amt);

    // Orbit: point at a new focus (no-op in Free).
    void Follow(const glm::dvec3& p);
    // Point at a DIFFERENT subject: the aim offset framed the old one, so it
    // goes with it (#919). Follow() re-aims at the same subject and keeps the
    // framing.
    void setSubject(const glm::dvec3& p);
    // Orbit zoom (clamped so it can never cross the focus) (no-op in Free).
    void wheel(double amt);

    // Look controls (Orbit turntable / Free 6DOF). No-op in First: the view
    // is locked to the ship axis.
    void Pitch(double angle);
    void RotateY(double angle);
    void Roll(double angle);

    // Aim offset in screen pixels (Orbit only). Dragging right puts the
    // subject right: the image follows the cursor.
    void PanPx(double dxPx, double dyPx);
    // Back to the focus dead centre.
    void resetPan();

    void setAspect(float _aspect);
    void setViewport(int w, int h);
    void setFov(float _fov);
    // Live +side stop, rad: what clampOrbitPitch() holds and what #876's
    // cam-log prints as hi=.
    double orbitHiStop() const;
    // Live -side stop, rad (negative). The ordering is a NaN trap, not
    // cosmetics -- see orbitLoStop().
    double orbitLoStop() const;
    const glm::dvec3& GetPos() const;
    const glm::dvec3& GetRenderOrigin() const { return renderOrigin; }
    const glm::dvec3& GetForward() const;
    // By reference: the draw cull and the per-leaf MVP call these once per node.
    const glm::mat4 &GetProjection() const;
    const glm::dmat4 &GetView() const;

    // Enter (or return to) Free at an explicit pose (the --free-cam-* init).
    // Orthogonalises up against forward, then recomputes the view.
    void setFreePose(const glm::dvec3& p, const glm::dvec3& fwd, const glm::dvec3& up);

private:
    // Unit focus->camera offset in the ref frame. Pitch positive toward ref -ẑ.
    glm::dvec3 orbitOffset() const;

    // Hold orbitPitch inside [orbitLoStop(), orbitHiStop()]. Called by Pitch()
    // and ComputeView(), so a stop that moved cannot leave the view outside.
    void clampOrbitPitch();

    // Hold panYaw/panPitch inside the frame-edge stops, then the composed
    // circle. Called by PanPx() and ComputeView(), so an fov change or resize
    // cannot leave a pan the current view no longer shows.
    void clampPan();

    // The screen's own px-per-radian at the focus, so an MMB drag carries the
    // subject with the cursor (#919).
    double panPxPerRad() const;

    // Refresh frustumSin/Cos from fov and aspect; call whenever the projection
    // is rebuilt.
    void computeFrustumAngles();

    // The projection for the current mode: ortho box or reverse-Z infinite-far
    // perspective. Every site that changes fov/aspect/ortho calls this, so the
    // projection and frustum half-angles cannot disagree.
    void rebuildProjection();

    // Shared view-matrix construction (NaN-safe when looking along up). cam is
    // the camera position in the render frame.
    void buildView(const glm::dvec3& zAxis, const glm::dvec3& upHint, const glm::dvec3& cam);
};

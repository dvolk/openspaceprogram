//
// The headless sim kernel (#1685 P1 S4.7 / S4.7b): step(World&, const Inputs&,
// double dt, Sink&, View&) runs with no SDL_Init, no Game, no GL context. This
// is the P1 done-when -- the kernel is a function a headless caller can drive,
// and S4.7b's proof that it links and runs WITHOUT game.o (the TU split that
// moved the World methods into world.cpp and the kernel into tick.cpp).
//
// Pins:
//   * step() constructs + runs headless: a parked ship, PAUSED, N ticks, and
//     the hull neither drifts nor gains velocity -- the paused branch moves
//     nothing, with the world owned by the caller;
//   * the clock bookkeeping is right: paused means tickSim()==0, so w.time stays
//     put while logic_ticks counts every tick that ran;
//   * the whole World/View/Inputs/Sink surface is constructible without SDL or
//     a Game -- the kernel reads no UI.
//
// Blind to: gravity, thrust, aero, rails, contacts -- one paused hull, no forces
// beyond what a parked ship feels. Running-physics integration is
// test_physics_kernel's job (the Bullet engine) and the e2e flight beds (the
// whole game); this bed exists so the KERNEL can be stepped without them. The
// paused branch's syncInsolation/powerTick also run here, but with a null star
// and a bare PartDef their effects are indistinguishable from defaults, so the
// bed cannot pin them -- e2e owns that path.
//
// Runs from the repo root:
//   make test   (or: make test_step_kernel to build + run just this bed)

#include "btcommon.h"

#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <vector>

#include <glm/glm.hpp>

#include "world.h"      // World, simWorld
#include "tick.h"       // step()
#include "view.h"       // View, ToastMsg
#include "shipview.h"   // ShipView
#include "partsel.h"    // PartSel
#include "inputs.h"     // Inputs, ClockSource
#include "keys.h"       // SlotProbe, KeyBindings, Slot
#include "siminput.h"   // SimKeyPress (the presses vector's element type)
#include "sink.h"       // Sink
#include "vehicle.h"    // Vehicle
#include "part.h"       // Part, PartDef
#include "physics.h"    // PhysicsEngine
#include "terrain.h"    // TerrainBody
#include "frame.h"      // Frame
#include "system.h"     // System
#include "crew.h"       // CrewRoster
#include "recorder.h"   // RecRing
#include "audio.h"      // Audio
#include "camera.h"     // Camera
#include "tchecks.h"

/* A hand-built ship, the test_physics_kernel shape: `defs` must outlive the
   Vehicle (Part::def points into it), and a deque never reallocates. */
struct Ship {
    Vehicle *v;
    std::deque<PartDef> defs;
};

/* One box part: a Body owns the rigid body and the shape, the Part wraps both.
   Built exactly as test_physics_kernel's fixtures. */
static Part *addBoxPart(Ship &s, double mass) {
    btBoxShape *shape = new btBoxShape(btVector3(1.0, 1.0, 1.0));
    btVector3 I;
    shape->calculateLocalInertia(mass, I);
    btRigidBody::btRigidBodyConstructionInfo ci(mass, 0, shape, I);
    Body *b = new Body;
    b->btBody = new btRigidBody(ci);
    b->shape = b->btBody->getCollisionShape();
    b->mass = mass;

    s.defs.push_back(PartDef{});
    Part *p = new Part;
    p->body = b;
    p->def = &s.defs.back();
    s.v->parts.push_back(p);
    return p;
}

/* The log outlet: counts what the kernel writes instead of printing it, so the
   test's own output stays clean. A parked paused ship logs nothing, but the
   count is the assertion that step() reached the sink path without noise. */
struct CountSink : Sink {
    int lines = 0;
    void log(const char *fmt, va_list ap) override {
        (void)fmt; (void)ap;
        lines++;
    }
};

int main() {
    printf("== step kernel (#1685 P1 S4.7): a parked ship, no SDL_Init, no Game ==\n");

    /* --- the world's static content: one body + its frame, and the system ----
       Heap-allocated: ~TerrainBody deletes the frame it owns, so a stack frame
       would double-free. The ship points into these, so it dies BEFORE the body. */
    TerrainBody *body = new TerrainBody;
    body->name = "step-test-body";
    Frame *frame = new Frame;
    frame->name = "step-test-body";
    frame->body = body;
    body->frame = frame;
    // No spin frame: the inertial node IS the body-centred axes.

    /* Value-init zeroes System's uninitialised root/home pointers; root stays
       null because the PAUSED branch passes w.sys->root to syncInsolation, and
       ComputeTerrainShadow treats a null star as fully lit. */
    System sys{};
    sys.bodies.push_back(body);

    CrewRoster roster{};
    std::vector<PartSel> partSels;

    /* --- the parked ship ---------------------------------------------------
       init() builds the hull compound without entering a world; placeShip gives a
       valid COM for syncInsolation. Never AddBody'd, so ~Vehicle skips RemoveBody. */
    Ship s;
    s.v = new Vehicle;
    s.v->name = "step-test";
    addBoxPart(s, 100.0);
    s.v->controller = s.v->parts[0];
    s.v->init();
    CHECK_TRUE(s.v->hull != nullptr, "init() built a hull");
    s.v->placeShip(glm::dvec3(0.0, 0.0, 0.0), glm::dmat3(1.0));
    // SoI placement: m_parent + frame, the two syncInsolation asserts on. Written
    // directly rather than via setSoi (a headless fixture skips the journal).
    s.v->frame = frame;
    s.v->m_parent = body;

    /* --- the world the kernel steps ---------------------------------------- */
    World w;
    w.physics = std::make_unique<PhysicsEngine>();
    w.sys = &sys;
    w.roster = &roster;
    w.partSels = &partSels;
    w.vehicles.push_back(s.v);
    w.ship = s.v;
    w.time_accel = 0;              // PAUSED: the kernel runs the paused branch
    w.dt = 1.0 / 60.0;
    w.accumulator = 0.0;

    /* --- the presentation collaborators, all scratch -----------------------
       Every View member is a reference into these locals; they outlive the View.
       cam stays null: the paused path derefs no camera (no free-cam, no EVA). */
    Camera *cam = nullptr;
    int cam_speed = 1;
    bool impactFlashRequested = false;
    ShipView ship_view{};          // the render-frame snapshot: ref plane + recSample columns
    int map_plane = 0;             // the orbit map's RefPlaneMode: [orbitlog] ref plane
    std::vector<ToastMsg> toasts;
    RecRing rec_ring;
    bool ring_armed = false;
    Uint32 ring_t0_ms = 0;
    bool rec_paused = false;
    Audio audio;
    View view{cam, cam_speed, impactFlashRequested, ship_view, map_plane, toasts,
              rec_ring, ring_armed, ring_t0_ms, rec_paused, audio};

    /* --- the input product -------------------------------------------------
       A cleared bind list so held() never reads keyState (null here) + an empty
       press list: no key held. The scripted clock is pure arithmetic, no SDL. */
    KeyBindings binds;
    for(auto &slotBinds : binds.perSlot) { slotBinds.clear(); }
    std::vector<SimKeyPress> presses;

    Inputs in;
    in.held.keyState = nullptr;
    in.held.mods = 0;
    in.held.binds = &binds;
    in.held.presses = &presses;
    in.clock.scripted = true;
    in.clock.dt = w.dt;
    in.clock.frame_now_ms = 0;
    in.ctl_pilot = false;
    in.ctl_free_cam = false;

    CountSink sink;

    /* --- step it: N paused ticks ------------------------------------------
       The accumulator is fed loop-side (feedFrameClock does this in play); here
       one frame's worth per step() call drains to exactly one logic tick. */
    const glm::dvec3 p0 = GetPosition(s.v->hull);
    const int N = 250;
    for(int i = 0; i < N; i++) {
        w.accumulator += w.dt;
        step(w, in, w.dt, sink, view);
    }
    const glm::dvec3 p1 = GetPosition(s.v->hull);

    CHECK(w.logic_ticks == N, "N paused ticks each ran one logic tick");
    CHECK_NEAR(w.time, 0.0, 1e-12, "paused: tickSim()==0, the sim clock stays put");
    CHECK(glm::length(p1 - p0) < 1e-9, "a parked hull does not drift over N ticks");
    CHECK(glm::length(GetVelocity(s.v->hull)) < 1e-9,
          "and gains no velocity from standing still");
    CHECK(sink.lines == 0, "a parked paused ship logs nothing");

    /* --- teardown: ship before the body it points into ---------------------
       ~TerrainBody deletes the frame it owns, so the frame is freed with the
       body -- never delete it separately (double-free). */
    delete s.v;
    delete body;

    printf("%d checks, %d red\n", g_checks, g_failures);
    return g_failures != 0;
}

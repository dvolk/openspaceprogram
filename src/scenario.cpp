// scenario.cpp -- the spawn scenario table and its pure lookups (#1685 P3). The
// table (kScenarios) is the data behind scenario_by_name/count/name_at/dev_only_at;
// it lives here, not in a header, so the array has exactly one definition. Pure over
// ScenarioDef + constants.h -- no world, no Game, no Bullet.
#include "scenario.h"

#include <cassert>     // the enumerate accessors assert their index
#include <stdexcept>   // scenario_by_name throws on an unknown name

#include "constants.h"  // kInertialOrbitFrac: the inertial bed's shell fraction

/* Starting scenarios. Named members (#715) -- a positional row can mis-assign
   and still build; name/dev_only/ell_phase carry no default, so an omitted
   dev_only hands a dev bed to the player. Keep members in struct order. */
static const ScenarioDef kScenarios[] = {
    {.name = "pad", .dev_only = false, .on_pad = true, .ell_phase = -1},
    {.name = "rot-orbit", .dev_only = true, .alt_frac = 0.85, .ell_phase = -1},
    /* Same bed about the EQUATOR rather than the rail plane (#182): they differ by
       exactly the axial tilt. */
    {.name = "rot-orbit-eq", .dev_only = true, .alt_frac = 0.85, .ell_phase = -1,
     .eq_plane = true},
    {.name = "inertial-orbit", .dev_only = true, .alt_frac = kInertialOrbitFrac,
     .ell_phase = -1},
    {.name = "high-orbit", .dev_only = true, .alt_frac = 5.0, .ell_phase = -1},
    {.name = "high-polar", .dev_only = true, .alt_frac = 5.0, .polar = true,
     .ell_phase = -1},
    /* In-atmosphere "flying" beds (science.h). atmo_frac is a fraction of the
       atmosphere top, matching the science bands, so a bed lands in its band on
       every body (#99). */
    {.name = "flying-low", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true},
    {.name = "flying-high", .dev_only = true, .alt_frac = 0.5, .ell_phase = -1,
     .atmo_frac = true},
    /* flying-low's altitude, but SUBORBITAL: at circular speed the spawn is a
       chute-entry rig, not an airframe test. 0.08 of the air-relative circular
       speed starts level, but the stall multiple it buys varies by body and by the
       air (#451's per-body numbers want re-measuring; #693's flying-trim below is
       the fix that stops them mattering). What the bed does not fix is what it
       exposes: at these speeds the hulls drag as bluff bodies and the aero torque
       weathervanes them to zero AoA, which zeroes their lift (#454/#399). */
    {.name = "flying-slow", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true, .speed_frac = 0.08},
    /* The same altitude band at an airspeed an airframe CRUISES at rather than
       2.5x it (flying-slow's fraction spends the first 40 s of every run trading
       the excess for height through a phugoid). This one starts near the trim point
       (~80 m/s of air on Kerbin): the bed gives the airspeed, the airframe brings
       the angle of attack, and the launch AoA prints on the Spawn line so an
       untrimmed bed is visible without a --drag-log (#569). CAVEAT: the 0.0356
       factor was chosen to BE the trim point in the 7 km air of its day; in today's
       denser air it is ~1.9x that, so runs open with a deeper zoom-climb -- it is
       gravity-keyed, not air-keyed, which is what flying-trim below fixes (#693). */
    {.name = "flying-cruise", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true, .speed_frac = 0.0356},
    /* The same height band keyed to the AIRFRAME instead of to gravity (#693). The
       authored number is a LOAD, q/g = 50.9 kg/m^2 (skiff_trim's settled glide), so
       the bed bills it in whatever field the body pulls with at the bed: q = load x
       g(alt), speed = sqrt(2 q / rho(alt)). Authoring a q instead would be off by
       exactly the body's gravity -- trim q = W/(S CL) carries the planet's g.
       Trim is still the hull's business: 50.9 is skiff_trim's load, so the untrimmed
       hulls start off-trim by construction; deriving it from the hull needs a trim
       AoA, and no code has one yet (#569). */
    {.name = "flying-trim", .dev_only = true, .alt_frac = 0.1, .ell_phase = -1,
     .atmo_frac = true, .speed_load = 50.9},
    {.name = "ellipse-peri", .dev_only = true, .ell_phase = 0, .peri_alt = 10e3,
     .apo_alt = 1000e3},
    {.name = "ellipse-apo", .dev_only = true, .ell_phase = 1, .peri_alt = 10e3,
     .apo_alt = 1000e3},
    {.name = "ellipse-mid", .dev_only = true, .ell_phase = 2, .peri_alt = 10e3,
     .apo_alt = 1000e3},
    /* Periapsis under the surface: the departure shape a burn leaves behind
       (high and receding, conic meets the ground). Rails must accept it. */
    {.name = "ellipse-low", .dev_only = true, .ell_phase = 2, .peri_alt = -100e3,
     .apo_alt = 2000e3},
    {.name = "escape", .dev_only = true, .alt_frac = 0.85, .ell_phase = -1,
     .esc_frac = 2.0},
    /* the absolute-radius distance ladder (see ScenarioDef) */
    {.name = "neptune", .dev_only = true, .ell_phase = -1, .abs_r = 4.495e12},
    {.name = "oort", .dev_only = true, .ell_phase = -1, .abs_r = 1.0e15},
    {.name = "interstellar", .dev_only = true, .ell_phase = -1, .abs_r = 1.0e17},
    /* Heliocentric beds at a planet's semi-major axis (abs_r from
       res/systems/solar_system*.json). The transfer planner only lists children of the
       orbited body, so a planet->planet transfer needs a Sun-centred start. */
    {.name = "heli-mercury", .dev_only = true, .ell_phase = -1, .abs_r = 5.7914e10},
    {.name = "heli-earth", .dev_only = true, .ell_phase = -1, .abs_r = 1.4961e11},
    {.name = "heli-jupiter", .dev_only = true, .ell_phase = -1, .abs_r = 7.7815e11},
    {.name = "heli-uranus", .dev_only = true, .ell_phase = -1, .abs_r = 2.8698e12},
};

const ScenarioDef *scenario_by_name(const std::string &name) {
    for(size_t i = 0; i < sizeof(kScenarios) / sizeof(kScenarios[0]); i++) {
        if(kScenarios[i].name == name) { return &kScenarios[i]; }
    }
    std::string avail;
    for(size_t i = 0; i < sizeof(kScenarios) / sizeof(kScenarios[0]); i++) {
        if(i) { avail += ", "; }
        avail += kScenarios[i].name;
    }
    throw std::runtime_error("unknown scenario '" + name
                             + "' (available: " + avail + ")");
}

size_t scenario_count() {
    return sizeof(kScenarios) / sizeof(kScenarios[0]);
}

const char *scenario_name_at(size_t i) {
    assert(i < scenario_count());
    return kScenarios[i].name;
}

bool scenario_dev_only_at(size_t i) {
    assert(i < scenario_count());
    return kScenarios[i].dev_only;
}

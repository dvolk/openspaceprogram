#pragma once

// actuators.h -- turning a DEMANDED attitude torque into per-actuator setpoints
// (glm + vector only, so tests/ can pin it without the render/physics chain).
// One row set answers both actuatorTorqueAbout() -- the capability the slew law
// budgets -- and actuatorSolveInto(), which splits one demand (#576): the first
// bounds the second, never promises it. Torque-only rows; FORCE stays rcs.h's.
// Rows are container templates: authority rows cannot re-enter the heap (docs/aero.md).

#include <array>
#include <cmath>
#include <vector>

#include <glm/glm.hpp>

/* One actuator row. `axis`: the direction torque levers along, SCALED by what a
   unit of the row's own demand buys (wheel: unit drum axis, N m; fin: mount-derived
   N m per radian). `limit` bounds both ways unless `one_way`: a bell pushes ALONG
   +axis only (#595). Zero/NaN axis buys nothing; an infinite one cannot be authored. */
struct ActuatorRow {
    glm::dvec3 axis = glm::dvec3(0.0);
    double limit = 0.0;
    bool one_way = false;
};

/* The N m these actuators can bring to bear ABOUT `dir` (any length; a zero or
   NaN direction buys nothing) -- the most they can produce with each actuator
   free to spend itself, so actuatorSolve's answer about `dir` can only be shorter.
   Two rows on one line buy its capacity once; a one-way row counts only where it
   can push, so a ring fitted the wrong way round cannot look steerable. */
template<class Rows>
inline double actuatorTorqueAbout(const Rows &rows,
                                 const glm::dvec3 &dir) {
    const double d2 = glm::dot(dir, dir);
    if(!(d2 > 0.0)) { return 0.0; }
    const glm::dvec3 u = dir / std::sqrt(d2);
    double t = 0.0;
    for(const ActuatorRow &r : rows) {
        if(!(glm::dot(r.axis, r.axis) > 0.0) || !(r.limit > 0.0)) { continue; }
        const double c = glm::dot(r.axis, u);
        t += r.limit * (r.one_way ? (c > 0.0 ? c : 0.0) : std::fabs(c));
    }
    return t;
}

/* The R/P/Y split of a torque or actuator set in the hull's attitude basis
   (Vehicle::attitudeBasis(), columns [port, up, nose] -- the first points LEFT).
   Roll about the nose, pitch about ax[0] (the column [grndlog] pitch= and [drag]
   tauP= dot against), yaw about up. Every term is fabs(): how hard, not which way. */
inline std::array<double, 3> torqueRpY(const glm::dvec3 &tau, const glm::dmat3 &ax) {
    return { std::fabs(glm::dot(tau, ax[2])), std::fabs(glm::dot(tau, ax[0])),
             std::fabs(glm::dot(tau, ax[1])) };
}

template<class Rows>
inline std::array<double, 3> actuatorRpY(const Rows &rows,
                                         const glm::dmat3 &ax) {
    return { actuatorTorqueAbout(rows, ax[2]), actuatorTorqueAbout(rows, ax[0]),
             actuatorTorqueAbout(rows, ax[1]) };
}

namespace actuators {

/* One actuator LINE: the direction it levers torque along and the N m all the
   rows grouped onto it can carry together; SENSE vs line is `one_way` below. */
struct Line {
    glm::dvec3 dir = glm::dvec3(0.0);
    double capacity = 0.0;
    bool one_way = false;   // the line carries +q only (a bell, not a drum: #595)
};

/* Every work buffer the solve uses, sized to the biggest solve seen; held per hull
   (Vehicle::attScratch_) so an actuated substep allocates nothing after warmup. ONE
   solve at a time: the #595 bell mop-up takes it in turn after drums-and-fins. TRAP:
   `rows` is the CALLER's -- a Scratch buffer passed as rows gets erased mid-walk by
   out.lines.clear(), and the signature has nothing to stop that. Setpoints describe
   the LAST solve's row set only; every buffer is resized and overwritten before read. */
struct Scratch {
    std::vector<double> setpoints;  // solution: per-row ask (N m, radians for a fin)
    std::vector<Line> lines;        // the grouped lines, rebuilt every solve
    std::vector<int> lineOf;        // per row: which line it fell on, -1 if a dead row
    std::vector<double> sense;      // per row: +1/-1 along its line's chosen sense
    std::vector<double> share;      // per row: its N m of its line's capacity
    std::vector<double> mag;        // per row: |axis|, its N m per unit of setpoint
    /* Per line: the N m it is carrying. Zeroed every solve -- coordinate descent
       starts here and its answer is not unique for near-parallel lines, so a
       carried-over q would make the per-drum split depend on last substep's demand. */
    std::vector<double> q;
};

}  // namespace actuators

/* Fit `demand` (N m) into the rows: one scalar per row inside +/- its limit, so
   the sum lands as close to `demand` as the ratings allow. Returns the DELIVERED
   vector, shorter where rows cannot follow -- an axis with no actuator buys
   nothing. The descent's per-row split is NOT unique: bill the converged total. */
template<class Rows>
inline glm::dvec3 actuatorSolveInto(const Rows &rows, const glm::dvec3 &demand,
                                    actuators::Scratch &out) {
    out.setpoints.assign(rows.size(), 0.0);
    /* A NaN demand asks for nothing, and it has to be answered here: the sweep's
       clamp reads `fabs(want) <= capacity`, which a NaN fails into the NEGATIVE
       limit, i.e. a poisoned demand would command full torque against itself. */
    if(!std::isfinite(demand.x) || !std::isfinite(demand.y)
    || !std::isfinite(demand.z)) { return glm::dvec3(0.0); }
    /* assign() into the Scratch, not a fresh vector: a hull's reached capacity gets
       reused, and a resize-down leaves the rows past rows.size() unread (#645).
       lines, lineOf, setpoints and q MUST be reset -- dropping any of the first
       three reddens test_actuators. sense/share/mag are defensive fills: the solve
       writes every live row and never reads a dead row's. */
    out.lines.clear();
    out.lineOf.assign(rows.size(), -1);
    out.sense.assign(rows.size(), 0.0);
    out.share.assign(rows.size(), 0.0);
    out.mag.assign(rows.size(), 0.0);
    for(size_t k = 0; k < rows.size(); k++) {
        const double m2 = glm::dot(rows[k].axis, rows[k].axis);
        if(!(m2 > 0.0) || !(rows[k].limit > 0.0)) { continue; }
        const double m = std::sqrt(m2);
        const glm::dvec3 dir = rows[k].axis / m;
        int hit = -1;
        /* A one-way row's line is a SENSE: same-way bells share one line's capacity,
           opposing bells are two lines (cancelling costs propellant on both). One-way
           and two-sided rows never share a line, so a clamp is unambiguous. `tol` is
           for axes agreeing within rounding, not "nearly parallel" (two real lines). */
        const double tol = 1.0 - 1e-9;
        for(size_t j = 0; j < out.lines.size(); j++) {
            if(out.lines[j].one_way != rows[k].one_way) { continue; }
            const double d = glm::dot(dir, out.lines[j].dir);
            if(rows[k].one_way ? d > tol : std::fabs(d) > tol) { hit = (int)j; break; }
        }
        if(hit < 0) {
            out.lines.push_back({ dir, 0.0, rows[k].one_way });
            hit = (int)out.lines.size() - 1;
        }
        const double w = rows[k].limit * m;
        out.lines[hit].capacity += w;
        out.lineOf[k] = hit;
        out.sense[k] = (glm::dot(dir, out.lines[hit].dir) >= 0.0) ? 1.0 : -1.0;
        out.share[k] = w;
        out.mag[k] = m;
    }
    if(out.lines.empty()) { return glm::dvec3(0.0); }

    out.q.assign(out.lines.size(), 0.0);        // N m each line is currently carrying
    for(int sweep = 0; sweep < 32; sweep++) {
        double moved = 0.0;
        for(size_t j = 0; j < out.lines.size(); j++) {
            /* Best contribution given the other lines, clamped to capacity and to the
               line's SENSE -- a bell's is [0, capacity], never braking (#595). */
            glm::dvec3 rest(0.0);
            for(size_t i = 0; i < out.lines.size(); i++) {
                if(i != j) { rest += out.q[i] * out.lines[i].dir; }
            }
            const double want = glm::dot(demand - rest, out.lines[j].dir);
            const double hi = out.lines[j].capacity;
            const double lo = out.lines[j].one_way ? 0.0 : -hi;
            const double take = (want > hi) ? hi : (want < lo ? lo : want);
            moved = std::fmax(moved, std::fabs(take - out.q[j]));
            out.q[j] = take;
        }
        if(moved <= 1e-12 * (glm::length(demand) + 1.0)) { break; }
    }
    glm::dvec3 delivered(0.0);
    for(size_t j = 0; j < out.lines.size(); j++) { delivered += out.q[j] * out.lines[j].dir; }
    for(size_t k = 0; k < rows.size(); k++) {
        const int j = out.lineOf[k];
        if(j < 0) { continue; }      // a dead row is asked to do nothing
        const double along = out.q[j] * (out.share[k] / out.lines[j].capacity);
        out.setpoints[k] = out.sense[k] * along / out.mag[k];
    }
    return delivered;
}

/* Test-side wrapper: one-shot Scratch, the per-row answer copied into the caller's
   vector. No game code calls it -- the hull's own Scratch is the only hot caller (#645). */
template<class Rows>
inline glm::dvec3 actuatorSolve(const Rows &rows, const glm::dvec3 &demand,
                                std::vector<double> &setpoints) {
    actuators::Scratch once;
    const glm::dvec3 delivered = actuatorSolveInto(rows, demand, once);
    setpoints = once.setpoints;
    return delivered;
}

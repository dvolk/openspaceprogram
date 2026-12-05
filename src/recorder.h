// recorder.h -- the flight recorder's channel table and row grammar (#662, #674).
// A row is one line in the flight logs' grammar ("t=... key=value ..."), so a
// harness that parses [drag]/[orbit] rows parses a trace too.
// Every channel is a number the game ALREADY publishes (the physics pass or
// ShipView); the recorder computes nothing, so a recorded value and a logged one
// cannot disagree -- the one-seam law #665 put on the instrument parts.

#pragma once

#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <initializer_list>
#include <vector>

#include "constants.h"  // kAoAFlowFloor (recFuel's "is there a flow to travel through")

// Version law: every version only APPENDS channels -- nothing renamed, nothing
// removed -- so a reader from any earlier version keeps every key it knew.
// v2 (#674) frame readouts, v3 (#675) ascent profile, v4 (#972) seams,
// v5 (#947) crossflow, v6 (#1097) body lift, v7 (#1333) fuel, v8 (#1337) sim=.
static const int kRecVersion = 8;

// The channels, in row order: the header line's contract with a reader.
inline const char *recChannels() {
    return "t alt_asl alt_agl v v_surf v_orb vs hs lat lon pitch roll hdg dv acc"
           " rho F L Cd A aoa beta cpl ind side sidecp blift blcp chute T p a mach mass thr stg"
           " q gamma dv_exp grav drag steer burns seams flow veff fpd sim";
}

// Dash rules come from where a number comes from, not how sure the pass sounded
// (#560): aoa/cpl/ind wait for a flow worth reading; beta waits for a flow whose
// YAW is (#787, stricter); T/p/a/mach wait for air (drag.h answers 0.0 with no
// air, and that is not a temperature); the frame group waits for a snapshot of
// THIS hull (an unfilled ShipView reads zeros, #235). A 0 elsewhere is a reading.
// A NaN field means "dash this column"; only those channels are NaN on purpose.
struct RecSample {
    double t = 0.0;        // run seconds: the log clock since THIS trace began
    double sim = 0.0;      // mission seconds (g.time): the other columns are per mission
                           // second, so differencing t= gets the warp factor wrong (#1337)
    double alt_asl = 0.0;  // metres above the datum (lastDragAlt)
    double alt_agl = 0.0;  // metres above the ground under the hull (ShipView)
    double v = 0.0;        // |velocity in the physics frame| -- [drag]'s |v|
    double v_surf = 0.0;   // surface frame: what the ground sees go past
    double v_orb = 0.0;    // the conic's speed -- ORBITAL window's Speed
    double vs = 0.0;       // vertical speed, + = climbing
    double hs = 0.0;       // horizontal (surface) speed
    double lat = 0.0, lon = 0.0;
    double pitch = 0.0, roll = 0.0, hdg = 0.0;   // surface-relative (render.cpp)
    /* The coarse one-burn figure (Vehicle::getDeltaV), NOT the Vessel Info window's
       staged plan; it can RISE when a stage separates (#948) -- do not assume
       monotonicity. */
    double dv = 0.0;
    double acc = 0.0;      // felt acceleration: |thrust + aero| / mass
    double rho = 0.0;      // air density the flight model stood in, kg/m3
    double F = 0.0;        // |aero force| (lift + drag), N
    double L = 0.0;        // |lift force|, N
    double Cd = 0.0;
    double A = 0.0;        // body silhouette facing the flow, m2
    double aoa = 0.0, beta = 0.0, cpl = 0.0, ind = 0.0;
    /* #947: crossflow normal bill (m^2) and its lever (+ ahead of the COM);
       --drag-log spells them SideCdA=/SideCp=. They ride the aoa gate. */
    double side = 0.0, sidecp = 0.0;
    /* #1097: BODY LIFT bill (signed m^2; q x it is the force's size, negative =
       net downforce) and its lever; --drag-log spells them BodyCdA=/BodyCp=.
       Same aoa gate; 0.00 is what every winged hull records. */
    double blift = 0.0, blcp = 0.0;
    double chute = 0.0;    // always a number: a parked chute IS 0 m2
    double T = 0.0, p = 0.0, a = 0.0, mach = 0.0;
    double mass = 0.0;     // kg, fuel and crew included
    double thr = 0.0;      // throttle, 0..1
    int stg = 0;           // the stage about to fire: the timeline's chapter marks
    /* #675 ascent profile, all published by the flight model. q is whole-hull dynamic
       pressure (v against the AIR, not the ground or the conic): 0 where there is no
       air IS the reading. gamma arrives NaN on purpose when there is no flight path --
       not "level". The four totals are running sums since the hull existed
       (losses.h); burns= is the per-burn identity, so a total splits by differencing
       across a burns= boundary. */
    double q = 0.0;
    double gamma = 0.0;
    double dv_exp = 0.0;
    double grav = 0.0;
    double drag = 0.0;
    double steer = 0.0;
    int burns = 0;
    /* #972: dock joints the hull carries (Vehicle::seams). Never dashed: 0 joints IS
       a reading, and its changes mark hull size changes stg= cannot. */
    int seams = 0;
    /* #1333: the FUEL side of the burn. flow is published, not derived
       (Vehicle::lastPropFlow: the kg that LEFT the tanks this tick; 0 when nothing
       burned, a reading). veff = push/flow [m/s] and fpd = flow/airspeed [kg/m] are
       ratios, worked out only in recFuel() below. Both dash while nothing burns: an
       efficiency with no burn is not a zero. */
    double flow = 0.0;
    double veff = 0.0;
    double fpd = 0.0;
};

/* #1333: the one place the two fuel ratios are worked out, so their gates exist once
   and a unit test can pin all four combinations. flow never dashes (a coast drew
   0 kg/s, and clearThrust() guarantees 0 every tick); veff dashes with no burn but
   NOT for want of air (a rocket in vacuum reads its authored exhaust velocity); fpd
   needs a burn AND a sky AND a flow worth a metre (kAoAFlowFloor). */
inline void recFuel(RecSample &s, double flowKgS, double thrustN,
                    double rho, double airV) {
    s.flow = flowKgS;
    const bool burning = flowKgS > 0.0;
    s.veff = burning ? thrustN / flowKgS : NAN;
    s.fpd = (burning && rho > 0.0 && airV > kAoAFlowFloor) ? flowKgS / airV : NAN;
}

// One row, no newline, into buf; length, or -1 when it did not fit (snprintf reports
// the length it wanted -- a half-written row is a parse error elsewhere). One format
// string on purpose: the row grammar is one thing to read and one to change.
inline int recRow(const RecSample &s, char *buf, size_t n) {
    if(buf == nullptr || n == 0) { return -1; }
    char aoa_txt[32], beta_txt[32], cpl_txt[32], ind_txt[32];
    char side_txt[32], sidecp_txt[32], blift_txt[32], blcp_txt[32];
    char t_txt[32], p_txt[32], a_txt[32], mach_txt[32];
    const bool flow = !std::isnan(s.aoa);   // one test, as --drag-log does
    if(flow) {
        snprintf(aoa_txt, sizeof aoa_txt, "%.1f", s.aoa);
        snprintf(cpl_txt, sizeof cpl_txt, "%.2f", s.cpl);
        snprintf(ind_txt, sizeof ind_txt, "%.3f", s.ind);
        snprintf(side_txt, sizeof side_txt, "%.2f", s.side);
        snprintf(sidecp_txt, sizeof sidecp_txt, "%+.2f", s.sidecp);
        // blift is a SIGNED sum (net downforce is a reading), so it prints its sign.
        snprintf(blift_txt, sizeof blift_txt, "%+.2f", s.blift);
        snprintf(blcp_txt, sizeof blcp_txt, "%+.2f", s.blcp);
    } else {
        snprintf(aoa_txt, sizeof aoa_txt, "-");
        snprintf(cpl_txt, sizeof cpl_txt, "-");
        snprintf(ind_txt, sizeof ind_txt, "-");
        snprintf(side_txt, sizeof side_txt, "-");
        snprintf(sidecp_txt, sizeof sidecp_txt, "-");
        snprintf(blift_txt, sizeof blift_txt, "-");
        snprintf(blcp_txt, sizeof blcp_txt, "-");
    }
    /* beta is NOT gated by `flow`: a flow can have an angle of attack and still no
       yaw along the hull's up axis (#787). Reusing the AoA test would print "nan"
       into a column whose missing values are all "-". */
    if(!std::isnan(s.beta)) {
        snprintf(beta_txt, sizeof beta_txt, "%.1f", s.beta);
    } else {
        snprintf(beta_txt, sizeof beta_txt, "-");
    }
    if(!std::isnan(s.T)) {
        snprintf(t_txt, sizeof t_txt, "%.1f", s.T);
        snprintf(p_txt, sizeof p_txt, "%.0f", s.p);
        snprintf(a_txt, sizeof a_txt, "%.1f", s.a);
        snprintf(mach_txt, sizeof mach_txt, "%.3f", s.mach);
    } else {
        snprintf(t_txt, sizeof t_txt, "-");
        snprintf(p_txt, sizeof p_txt, "-");
        snprintf(a_txt, sizeof a_txt, "-");
        snprintf(mach_txt, sizeof mach_txt, "-");
    }
    /* gamma dashes on its own NaN (#675), NOT with the frame group: a parked hull can
       have a full snapshot and no flight-path angle. */
    char gam_txt[32];
    if(!std::isnan(s.gamma)) { snprintf(gam_txt, sizeof gam_txt, "%.2f", s.gamma); }
    else { snprintf(gam_txt, sizeof gam_txt, "-"); }
    // The frame group dashes as a group: one snapshot describes all ten or none.
    char agl_txt[32], vsurf_txt[32], vorb_txt[32], vs_txt[32], hs_txt[32];
    char lat_txt[32], lon_txt[32], pit_txt[32], rol_txt[32], hdg_txt[32];
    if(!std::isnan(s.alt_agl)) {
        snprintf(agl_txt, sizeof agl_txt, "%.1f", s.alt_agl);
        snprintf(vsurf_txt, sizeof vsurf_txt, "%.2f", s.v_surf);
        snprintf(vorb_txt, sizeof vorb_txt, "%.2f", s.v_orb);
        snprintf(vs_txt, sizeof vs_txt, "%.2f", s.vs);
        snprintf(hs_txt, sizeof hs_txt, "%.2f", s.hs);
        snprintf(lat_txt, sizeof lat_txt, "%.6f", s.lat);
        snprintf(lon_txt, sizeof lon_txt, "%.6f", s.lon);
        snprintf(pit_txt, sizeof pit_txt, "%.1f", s.pitch);
        snprintf(rol_txt, sizeof rol_txt, "%.1f", s.roll);
        snprintf(hdg_txt, sizeof hdg_txt, "%.1f", s.hdg);
    } else {
        for(char *txt : {agl_txt, vsurf_txt, vorb_txt, vs_txt, hs_txt,
                         lat_txt, lon_txt, pit_txt, rol_txt, hdg_txt}) {
            txt[0] = '-';
            txt[1] = '\0';
        }
    }
    // The ratios dash on recFuel()'s gates, not a zero test here; flow never dashes.
    char veff_txt[32], fpd_txt[32];
    if(!std::isnan(s.veff)) { snprintf(veff_txt, sizeof veff_txt, "%.1f", s.veff); }
    else { snprintf(veff_txt, sizeof veff_txt, "-"); }
    if(!std::isnan(s.fpd)) { snprintf(fpd_txt, sizeof fpd_txt, "%.5f", s.fpd); }
    else { snprintf(fpd_txt, sizeof fpd_txt, "-"); }
    // flow gets five decimals: cruise burns are ~0.02 kg/s, and flow x veff must
    // reproduce the push, which a .001 ruler stops doing.
    const int wrote = snprintf(buf, n,
                               "t=%.2f alt_asl=%.1f alt_agl=%s v=%.2f v_surf=%s"
                               " v_orb=%s vs=%s hs=%s lat=%s lon=%s pitch=%s roll=%s"
                               " hdg=%s dv=%.1f acc=%.2f rho=%.5g F=%.2f L=%.2f"
                               " Cd=%.3f A=%.2f aoa=%s beta=%s cpl=%s ind=%s"
                               " side=%s sidecp=%s blift=%s blcp=%s chute=%.2f"
                               " T=%s p=%s a=%s mach=%s mass=%.1f thr=%.2f stg=%d"
                               " q=%.1f gamma=%s dv_exp=%.1f grav=%.1f drag=%.1f"
                               " steer=%.1f burns=%d seams=%d"
                               " flow=%.5f veff=%s fpd=%s sim=%.2f",
                               s.t, s.alt_asl, agl_txt, s.v, vsurf_txt, vorb_txt,
                               vs_txt, hs_txt, lat_txt, lon_txt, pit_txt, rol_txt,
                               hdg_txt, s.dv, s.acc, s.rho, s.F, s.L, s.Cd, s.A,
                               aoa_txt, beta_txt, cpl_txt, ind_txt,
                               side_txt, sidecp_txt, blift_txt, blcp_txt, s.chute,
                               t_txt, p_txt, a_txt, mach_txt, s.mass, s.thr, s.stg,
                               s.q, gam_txt, s.dv_exp, s.grav, s.drag, s.steer,
                               s.burns, s.seams, s.flow, veff_txt, fpd_txt, s.sim);
    if(wrote < 0 || (size_t)wrote >= n) { return -1; }
    return wrote;
}

/* --- the channels the Recorder window can draw (#972) --------------------
   Keys are the trace's own channel names, so a legend row and a log column
   cannot disagree; `get` points at the member (test_recorder pins both). No
   axis assignment: the channels span decades in units, so each plots against
   its OWN min..max. The label is ONE static string used three times over:
   ImPlot keys items by hashing the label ("##" only truncates display), so
   live numbers in a label register a fresh item every frame; a key must never
   contain '#'. Curated: a channel not here is still in the file. */
struct RecChan {
    const char *key;                 // trace channel name = toggle/legend/plot label (static)
    double RecSample::*get;          // the reading itself
    bool dflt;                       // visible when the window first opens
    /* The unit, for the readout ONLY (#990): there the number is absolute, so a
       bare one asks which unit it is. Never with the key -- on a normalised axis
       a unit names a scale the axis does not carry. "" = dimensionless. */
    const char *unit;
};

static const RecChan kRecChans[] = {
    {"alt_asl", &RecSample::alt_asl, true,  "m"},
    {"v",       &RecSample::v,       true,  "m/s"},
    {"q",       &RecSample::q,       true,  "Pa"},
    {"aoa",     &RecSample::aoa,     true,  "deg"},
    {"vs",      &RecSample::vs,      false, "m/s"},
    {"gamma",   &RecSample::gamma,   false, "deg"},
    {"acc",     &RecSample::acc,     false, "m/s2"},
    {"dv",      &RecSample::dv,      false, "m/s"},
    {"thr",     &RecSample::thr,     false, ""},
    {"dv_exp",  &RecSample::dv_exp,  false, "m/s"},
    {"grav",    &RecSample::grav,    false, "m/s"},
    {"drag",    &RecSample::drag,    false, "m/s"},
    {"steer",   &RecSample::steer,   false, "m/s"},
    /* #1333: the fuel half, default off -- what a RANGE question is read from. */
    {"flow",    &RecSample::flow,    false, "kg/s"},
    {"veff",    &RecSample::veff,    false, "m/s"},
    {"fpd",     &RecSample::fpd,     false, "kg/m"},
};
static const int kRecNumCh = (int)(sizeof(kRecChans) / sizeof(kRecChans[0]));

/* --- the Recorder window's history (#972) --------------------------------
   The same samples the rows are made of: ONE sampler feeds both sinks, so a
   recorded number and a logged number cannot disagree.
   sim_t is the mission clock (g.time); the window plots against it, so a warp
   coast stays proportional, while the SAMPLING GATE stays run time. PLOT sim_t,
   NEVER s.t: s.t is the file's run clock, counted from the trace's opening, and
   a graph reading it is silently back on the wrong clock. */
struct RecPoint {
    RecSample s;
    double sim_t = 0.0;
};

struct RecRing {
    /* Cap is a MISSION-TIME decision, not a byte one: the ring has to hold a whole
       ascent. constexpr, not const: odr-use (std::min) needs the definition. */
    static constexpr int Cap = 4096;
    std::vector<RecPoint> p;   // sized on the first push
    int head = 0;              // next write slot
    int count = 0;             // samples held, never above Cap

    void push(const RecPoint &pt) {
        if(p.empty()) { p.resize(Cap); }
        const int last = (head - 1 + Cap) % Cap;
        /* A paused tick does not advance the clock: refresh the last point at the
           same x (as TimeSeries does) so a long pause cannot eat the ring. No
           assert on a backwards sim_t -- a load clears the ring. */
        if(count > 0 && p[last].sim_t == pt.sim_t) { p[last] = pt; return; }
        p[head] = pt;
        head = (head + 1) % Cap;
        if(count < Cap) { count++; }
    }

    // Oldest first: at(0) is the oldest sample still held.
    const RecPoint &at(int i) const {
        // count > 0 implies p was sized by the push that set it.
        assert(i >= 0 && i < count);
        return p[(head - count + i + Cap) % Cap];
    }

    /* The ring's slots as runs: ONE oldest-first while unwrapped, TWO once it has
       (the oldest sits at `head`). Fills idx[]/len[], returns 0/1/2. A plot must
       draw the runs separately -- joining them streaks a line across the whole
       flight. Cost: the segment between the runs goes undrawn, a gap one sample
       wide; that is not a bug to "fix" by joining. */
    int spans(int *idx, int *len) const {
        const int o = count ? (head - count + Cap) % Cap : 0;
        if(o + count <= Cap) {
            idx[0] = o;
            len[0] = count;
            return count ? 1 : 0;
        }
        idx[0] = o;   len[0] = Cap - o;
        idx[1] = 0;   len[1] = count - (Cap - o);
        return 2;
    }

    // Keeps the allocation; count is the only reader, as in TimeSeries.
    void clear() { head = 0; count = 0; }
};

/* min/max of one channel over the ring's real readings; *nread counts them so
   "flat at 0" differs from "nothing readable" (a dash is not a zero). Whole
   ring, not per span: the window scales both runs by ONE range or the line
   breaks at the wrap. */
inline void recExtent(const RecRing &ring, double RecSample::*get,
                      double *mn, double *mx, int *nread) {
    int idx[2], len[2];
    const int nspans = ring.spans(idx, len);
    double lo = 0.0, hi = 0.0;
    int n = 0;
    for(int s = 0; s < nspans; s++) {
        const RecPoint *b = ring.p.data() + idx[s];
        for(int i = 0; i < len[s]; i++) {
            const double v = b[i].s.*(get);
            // An Inf would make the range NaN and normalise the whole line away.
            if(std::isnan(v) || std::isinf(v)) { continue; }
            if(n == 0) { lo = hi = v; }
            else {
                if(v < lo) { lo = v; }
                if(v > hi) { hi = v; }
            }
            n++;
        }
    }
    *mn = lo;
    *mx = hi;
    *nread = n;
}

/* Mission-time extent, spelled out because implot fits an axis ONCE, on the frame
   the plot first appears (CanInitFit): a live recorder would stay pinned to
   however much flight the ring held then. min/max, not first/last: the ring keeps
   WRITE order and a load can move the clock underneath it. */
inline void recTimeExtent(const RecRing &ring, double *t0, double *t1) {
    int idx[2], len[2];
    const int nspans = ring.spans(idx, len);
    double lo = 0.0, hi = 0.0;
    int n = 0;
    for(int s = 0; s < nspans; s++) {
        const RecPoint *b = ring.p.data() + idx[s];
        for(int i = 0; i < len[s]; i++) {
            const double t = b[i].sim_t;
            if(n == 0) { lo = hi = t; }
            else {
                if(t < lo) { lo = t; }
                if(t > hi) { hi = t; }
            }
            n++;
        }
    }
    *t0 = lo;
    *t1 = hi;
}

/* The sample nearest a mission time (#990: the readout answers "what was q WHEN").
   at()-order is chronological, so a walk finds it; once per frame, cheap. Outside
   the ring's range it clamps to the nearest END, so the marker sits on a real
   sample. Only an empty ring gives -1. */
inline int recNearSample(const RecRing &ring, double t) {
    if(ring.count == 0) { return -1; }
    int best = 0;
    double bestD = -1.0;
    for(int i = 0; i < ring.count; i++) {
        const double d = std::fabs(ring.at(i).sim_t - t);
        if(bestD < 0.0 || d < bestD) { bestD = d; best = i; }
    }
    return best;
}

/* One reading in the readout's format: %.6g so samples decades apart stay
   distinguishable. Non-finite gets the trace's dash -- the window must not print
   "inf" where the file prints "-". Both the drawn rows and the [recwin] pin line
   go through here, so picture and log cannot disagree. */
inline void recFmtReading(const RecChan &c, const RecSample &s, char *buf, size_t n) {
    assert(buf != nullptr && n > 0);
    const double v = s.*(c.get);
    if(!std::isfinite(v)) { snprintf(buf, n, "-"); return; }
    snprintf(buf, n, "%.6g", v);
}

/* Chapter marks -- where the flight's story turned a page. seams=true: where the
   dock count changed; false: where the stage about to fire changed. The test is
   "differs from the sample before": both counters go DOWN as well as up, so a set
   of seen values would double-mark and miss transitions. Bounded at max (returns
   how many it stored). Walks spans()'s runs, as the plot will. */
static const int kRecMarkMax = 64;

inline int recMarks(const RecRing &ring, bool seams, double *xs, int max) {
    int idx[2], len[2];
    const int nspans = ring.spans(idx, len);
    if(nspans == 0) { return 0; }
    const RecPoint *first = ring.p.data() + idx[0];
    int prev = seams ? first[0].s.seams : first[0].s.stg;
    int n = 0;
    for(int s = 0; s < nspans; s++) {
        const RecPoint *b = ring.p.data() + idx[s];
        // The oldest sample is the first one's neighbour, not a transition.
        for(int i = (s == 0 ? 1 : 0); i < len[s]; i++) {
            const int now = seams ? b[i].s.seams : b[i].s.stg;
            if(now != prev) {
                if(n < max) { xs[n++] = b[i].sim_t; }
                prev = now;
            }
        }
    }
    return n;
}

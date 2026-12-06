// science.h -- experiments, career score, value model. Header-only; the family
// table is data (res/data/experiments.json).

#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>    // snprintf (#665)
#include <map>
#include <string>
#include <vector>

#include "calendar.h"   // Calendar + fmt_cal_compact
#include "constants.h"  // kFlyingLowFrac, kOrbitCutMargin

/* FlyingLow/High split the atmosphere at kFlyingLowFrac; orbit splits at
   orbitCutAlt. Altitude-based. */
enum class SciSituation : unsigned char {
    Landed,
    FlyingLow,
    FlyingHigh,
    LowOrbit,
    HighOrbit,
};

struct ExperimentDef {
    std::string type;                        // "observation", "materials study"
    int base_value = 10;                      // the base of scoreOf
    std::vector<SciSituation> valid_in;         // situations it can RUN in
    std::vector<SciSituation> biome_specific_in; // where biome is part of identity
    /* What it MEASURES, "" when nothing does (#665); the loader accepts only
       "" | "pressure" | "temperature". */
    std::string measures;
    bool validIn(SciSituation s) const {
        return std::find(valid_in.begin(), valid_in.end(), s) != valid_in.end();
    }
    bool biomeSpecificIn(SciSituation s) const {
        return std::find(biome_specific_in.begin(), biome_specific_in.end(), s)
            != biome_specific_in.end();
    }
};

// Set once at startup; unknown families fall back to base 10, biome-specific,
// valid everywhere.
inline std::vector<ExperimentDef> &experimentDefs() {
    static std::vector<ExperimentDef> defs;
    return defs;
}
// Throws std::runtime_error naming the file + offending field.
void loadExperimentDefs(const char *path);
inline const ExperimentDef *defFor(const std::string &type) {
    for(const ExperimentDef &d : experimentDefs()) {
        if(d.type == type) { return &d; }
    }
    return nullptr;
}

inline int baseValue(const std::string &type) {
    const ExperimentDef *d = defFor(type);
    return (d != nullptr) ? d->base_value : 10;
}
// Unknown family -> yes everywhere (never silently merge findings).
inline bool biomeSpecificIn(const std::string &type, SciSituation s) {
    const ExperimentDef *d = defFor(type);
    return (d != nullptr) ? d->biomeSpecificIn(s) : true;
}
inline bool experimentValidIn(const std::string &type, SciSituation s) {
    const ExperimentDef *d = defFor(type);
    return (d == nullptr) || d->validIn(s);
}

/* What an instrument read at the run (#665). Provenance, not identity: ==
   ignores it. `has` is not pressure == 0: vacuum IS 0 Pa, while a family that
   measures nothing has no reading at all. lon/lat are the near body's
   rotating-frame angles (equirect.h). */
struct Measurement {
    bool has = false;
    double pressure = 0.0;      // Pa, at the part's altitude
    double temperature = 0.0;   // K
    double alt_asl = 0.0;       // m above the sea-level datum
    double lon = 0.0;           // rad in [0, 2pi)
    double lat = 0.0;           // rad in [-pi/2, pi/2]
};

struct Experiment {
    // identity -- the uniqueness key; == compares ONLY these
    std::string type = "observation";
    std::string body;
    SciSituation situation = SciSituation::Landed;
    std::string biome;
    // provenance -- == ignores these
    double ran_at = 0.0;
    double recovered_at = 0.0; // 0 = not yet banked
    std::string kerbal;
    std::string ship;          // "" = free EVA
    Measurement meas;          // what the instrument read, if any (#665)

    // Key-only on purpose: repeats of one observation dedup to one bank.
    bool operator==(const Experiment &o) const {
        if(type != o.type || body != o.body || situation != o.situation) {
            return false;
        }
        if(!biomeSpecificIn(type, situation)) { return true; }
        return biome == o.biome;
    }
    bool operator!=(const Experiment &o) const { return !(*this == o); }
};

inline const char *situationName(SciSituation s) {
    switch(s) {
        case SciSituation::Landed:     return "landed";
        case SciSituation::FlyingLow:  return "flying low";
        case SciSituation::FlyingHigh: return "flying high";
        case SciSituation::LowOrbit:   return "low orbit";
        case SciSituation::HighOrbit:  return "high orbit";
    }
    return "low orbit";
}

inline const char *situationId(SciSituation s) {
    switch(s) {
        case SciSituation::Landed:     return "landed";
        case SciSituation::FlyingLow:  return "flying_low";
        case SciSituation::FlyingHigh: return "flying_high";
        case SciSituation::LowOrbit:   return "low_orbit";
        case SciSituation::HighOrbit:  return "high_orbit";
    }
    return "low_orbit";
}

inline SciSituation situationFromId(const std::string &id) {
    if(id == "landed")      { return SciSituation::Landed; }
    if(id == "flying_low")  { return SciSituation::FlyingLow; }
    if(id == "flying_high") { return SciSituation::FlyingHigh; }
    if(id == "high_orbit")  { return SciSituation::HighOrbit; }
    return SciSituation::LowOrbit;   // "low_orbit" + unknown (old saves)
}

inline std::string capitalizeFirst(std::string s) {
    if(!s.empty() && s[0] >= 'a' && s[0] <= 'z') {
        s[0] = (char)(s[0] - 'a' + 'A');
    }
    return s;
}

// "Landed observation of Midlands on Mun" -- "of <Biome>" only where specific.
inline std::string experimentName(const Experiment &e) {
    std::string n = capitalizeFirst(situationName(e.situation)) + " " + e.type;
    if(biomeSpecificIn(e.type, e.situation) && !e.biome.empty()) {
        n += " of " + capitalizeFirst(e.biome);
    }
    n += " on " + e.body;
    return n;
}

/* One spelling every reader prints (part window, Lab, Summary, [science] log).
   SI only: log lines get parsed, and a second unit in a field is a parser's bad
   day. "" for a family that measures nothing. */
inline void formatMeasurement(const Experiment &e, char *buf, size_t n) {
    if(buf == nullptr || n == 0) { return; }
    buf[0] = '\0';
    if(!e.meas.has) { return; }
    const ExperimentDef *d = defFor(e.type);
    const std::string what = (d != nullptr) ? d->measures : std::string();
    if(what == "pressure") {
        snprintf(buf, n, "%.1f kPa", e.meas.pressure / 1000.0);
    } else if(what == "temperature" && e.meas.temperature > 0.0) {
        /* 0 K is not a reading (no air); a barometer still prints 0.0 kPa in
           vacuum. */
        snprintf(buf, n, "%.1f K", e.meas.temperature);
    }
}

/* The reading with a leading gap ("... on Kerbin  89.3 kPa"), or "" -- so every
   reader appends one string and cannot drift. */
inline std::string measured(const Experiment &e) {
    char buf[64];
    formatMeasurement(e, buf, sizeof buf);
    return buf[0] != '\0' ? std::string("  ") + buf : std::string();
}

// Capacity is per FAMILY: Instrument = own family, 1; Courier = 1 per family;
// Container = unlimited; None = nothing.
enum class ExpStorage : unsigned char { None, Instrument, Courier, Container };

inline bool holdsExperiment(const std::vector<Experiment> &v,
                            const Experiment &e) {
    for(const Experiment &x : v) {
        if(x == e) { return true; }
    }
    return false;
}

// Append if not already held. True when stored (false = duplicate).
inline bool addExperiment(std::vector<Experiment> &v, const Experiment &e) {
    if(holdsExperiment(v, e)) { return false; }
    v.push_back(e);
    return true;
}

// The key's frequency in a log -- the diminishing-returns prevCount.
inline int countKey(const std::vector<Experiment> &v, const Experiment &e) {
    int n = 0;
    for(const Experiment &x : v) {
        if(x == e) { ++n; }
    }
    return n;
}

// The per-family ceiling helper.
inline int countFamily(const std::vector<Experiment> &v,
                       const std::string &type) {
    int n = 0;
    for(const Experiment &x : v) {
        if(x.type == type) { ++n; }
    }
    return n;
}

// Pure, so the ceiling is testable without a Part.
inline bool canHoldFinding(ExpStorage role, const std::string &ownFamily,
                           const std::vector<Experiment> &held,
                           const Experiment &e) {
    switch(role) {
        case ExpStorage::Instrument:
            if(e.type != ownFamily) { return false; }   // own family only
            break;
        case ExpStorage::Courier:
        case ExpStorage::Container:
            break;   // any family
        case ExpStorage::None:
        default:
            return false;
    }
    if(holdsExperiment(held, e)) { return false; }      // no exact duplicate
    if(role == ExpStorage::Container) { return true; }  // unlimited per family
    return countFamily(held, e.type) < 1;               // Instrument/Courier: 1
}

// ---- the value model ------------------------------------------------------

inline double situationWeight(SciSituation s) {
    switch(s) {
        case SciSituation::Landed:     return 1.0;
        case SciSituation::FlyingLow:  return 1.1;
        case SciSituation::FlyingHigh: return 1.2;
        case SciSituation::LowOrbit:   return 1.25;
        case SciSituation::HighOrbit:  return 1.5;
    }
    return 1.0;
}

// Body weight = TerrainBody::science_mult; unknown body -> 1.0 (home baseline).
inline double bodyWeightOf(const std::map<std::string, double> &bodyMult,
                           const std::string &body) {
    auto it = bodyMult.find(body);
    return (it != bodyMult.end()) ? it->second : 1.0;
}

// Full value on first recovery; each repeat halves it (floor 1).
inline int scoreOf(const Experiment &e, int prevCount, double bodyWeight) {
    int v = (int)std::lround(baseValue(e.type) * situationWeight(e.situation)
                             * bodyWeight);
    v = std::max(1, v);
    for(int i = 0; i < prevCount && v > 1; i++) { v /= 2; }
    return v;
}

/* `version` bumps on EVERY mutation so derived caches (Lab rows) can spot
   staleness. */
struct Career {
    int score = 0;
    std::vector<Experiment> recovered;
    std::size_t version = 0;

    // The (N+1)th bank of a key scores scoreOf(e, N, bodyWeight).
    int recover(const Experiment &e, double bodyWeight) {
        const int prev = countKey(recovered, e);
        const int gained = scoreOf(e, prev, bodyWeight);
        recovered.push_back(e);
        score += gained;
        ++version;
        return gained;
    }

    // Bulk write (a Load): one entry point, so the bump is not forgotten.
    void setFrom(int newScore, std::vector<Experiment> newLog) {
        score = newScore;
        recovered = std::move(newLog);
        ++version;
    }

    void reset() {
        score = 0;
        recovered.clear();
        ++version;
    }
};

// Points split fresh vs repeat, for the Flight Summary.
struct RecoverSummary {
    int gained = 0;
    int repeat = 0;
    std::vector<Experiment> fresh;
};

/* Deduped by key first: one observation held by N kerbals must bank ONCE, or N
   crew is a farming exploit. bodyMult: body -> science_mult. */
inline RecoverSummary recoverMany(Career &c, const std::vector<Experiment> &loot,
                                  const std::map<std::string, double> &bodyMult,
                                  double now) {
    RecoverSummary out;
    std::vector<Experiment> uniq;
    for(const Experiment &e : loot) {
        if(!holdsExperiment(uniq, e)) { uniq.push_back(e); }
    }
    for(const Experiment &e0 : uniq) {
        Experiment e = e0;
        e.recovered_at = now;   // stamp the bank time
        const double bw = bodyWeightOf(bodyMult, e.body);
        const bool isNew = !holdsExperiment(c.recovered, e);
        const int g = c.recover(e, bw);
        out.gained += g;
        if(isNew) {
            out.fresh.push_back(e);
        } else {
            out.repeat += g;
        }
    }
    return out;
}

// ---- the Lab display ------------------------------------------------------

// Two lines: name + dimmed provenance.
struct LabEntry {
    std::string line1;
    std::string line2;
};

// Science_mult as a plain-english tier; valueExact stays for the tooltip.
inline const char *valueWord(double v) {
    if(v < 1.1) { return "routine"; }
    if(v < 1.3) { return "modest"; }
    if(v < 1.5) { return "moderate"; }
    if(v < 1.7) { return "notable"; }
    if(v < 1.9) { return "significant"; }
    if(v < 2.2) { return "substantial"; }
    if(v < 2.6) { return "exceptional"; }
    return "extraordinary";
}

// A label/value pair, or a section title when header is set.
struct AtlasFact {
    std::string label;
    std::string value;
    bool header = false;
};

/* One pre-built Atlas row; a body row is followed by its station (#886) and
   site (#1294) sub-rows -- same list, same dump, so the two faces cannot
   disagree. */
struct AtlasRow {
    std::string rawName;      // a body name, or a sub-row's building id
    std::string title;        // dossier heading
    std::string name;         // indented + "(home)"/"(S)" marker (display)
    std::string valueWord;    // a sub-row leaves this empty
    double valueExact = 0.0;  // the raw science_mult (tooltip)
    long dv = 0;              // approach delta-v (50-rounded), or 0
    int discovered = 0;       // 0-100
    bool station = false;     // station sub-row: no tier/approach/%
    bool site = false;        // ground sub-row: likewise, and not map-marked
    std::string stationKind;  // "orbit"/"air" (#872) or "runway"/"pad" (#1282)
    int stations = 0;         // body row: station rows that follow
    int sites = 0;            // body row: ground rows that follow (#1294)
    std::vector<AtlasFact> facts;
};

/* #1334: which row CLASSES the Atlas and --atlas-dump show. It picks ROWS, not
   knowledge: a body's stations=/sites= counts stay full with rows hidden, and
   the dump prints hidden= so a filtered view is not mistaken for an empty
   system. */
struct AtlasFilter {
    bool moons = true;      // authored "type": "moon" (subtree included)
    bool stations = true;   // driven buildings (#886)
    bool runways = true;    // ground strips (#1294)
    bool pads = true;       // ground sites that are not strips
    bool allShown() const { return moons && stations && runways && pads; }
};
inline bool operator==(const AtlasFilter &a, const AtlasFilter &b) {
    return a.moons == b.moons && a.stations == b.stations &&
           a.runways == b.runways && a.pads == b.pads;
}

// One entry per bank; a 0 calendar degrades to name-only.
inline std::vector<LabEntry> labEntries(const std::vector<Experiment> &recovered,
                                        const Calendar &cal) {
    std::vector<LabEntry> out;
    out.reserve(recovered.size());
    for(const Experiment &e : recovered) {
        LabEntry r;
        char stamp[64];
        if(e.recovered_at > 0.0 &&
           fmt_cal_compact(cal, e.recovered_at, stamp, sizeof stamp)) {
            r.line1 = stamp;
            r.line1 += "  ";
        }
        r.line1 += experimentName(e);
        r.line1 += measured(e);
        if(e.ran_at > 0.0 &&
           fmt_cal_compact(cal, e.ran_at, stamp, sizeof stamp)) {
            r.line2 = "ran ";
            r.line2 += stamp;
        }
        if(!e.kerbal.empty()) {
            if(!r.line2.empty()) { r.line2 += "   "; }
            r.line2 += e.kerbal;
        }
        if(!e.ship.empty()) {
            if(!r.line2.empty()) { r.line2 += "   "; }
            r.line2 += e.ship;
        } else if(!e.kerbal.empty()) {
            r.line2 += "   (EVA)";
        }
        out.push_back(std::move(r));
    }
    return out;
}

// ---- the situation classifier --------------------------------------------

/* Cut [m ASL] = near-body (rotating-frame) SoI edge + margin; the inertial
   sphere would make high orbit nearly unreachable. */
inline double orbitCutAlt(double soi, double sea_level_radius) {
    // A swap compiles and makes the cut hugely negative; the SoI is outside.
    assert(soi >= sea_level_radius);
    return (soi - sea_level_radius) + kOrbitCutMargin;
}

/* Altitude only (no "falling" situation). isGrounded() has a tolerance, so a
   slow low hover reads as Landed. */
inline SciSituation situationFor(bool grounded, double altAsl, double atmoTop,
                                 double orbitCut) {
    if(grounded) { return SciSituation::Landed; }
    if(atmoTop > 0.0 && altAsl < atmoTop) {
        return (altAsl < kFlyingLowFrac * atmoTop)
                   ? SciSituation::FlyingLow
                   : SciSituation::FlyingHigh;
    }
    return (altAsl < orbitCut) ? SciSituation::LowOrbit : SciSituation::HighOrbit;
}

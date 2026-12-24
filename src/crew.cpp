// crew.cpp -- the roster: parsing + lookup (declarations in crew.h).

#include "crew.h"

#include <cmath>      // floor (the Kronecker sequence below)
#include <cstdio>
#include <fstream>
#include <numbers>    // phi / sqrt2 / sqrt3
#include <stdexcept>

#include <nlohmann/json.hpp>

const char *skill_name(Skill s) {
    switch(s) {
        case SkillPiloting:    return "piloting";
        case SkillScience:     return "science";
        case SkillEngineering: return "engineering";
        default: break;
    }
    return "unknown";
}

const KerbalProfile *CrewRoster::find(uint64_t id) const {
    for(const KerbalProfile &p : profiles) {
        if(p.id == id) { return &p; }
    }
    return nullptr;
}

namespace {
/* HSV to RGB with h in [0,1). */
glm::vec3 hsv_rgb(float h, float s, float v) {
    const float seg = h * 6.0f;
    const int i = (int)seg % 6;
    const float f = seg - (float)i;
    const float p = v * (1.0f - s);
    const float q = v * (1.0f - f * s);
    const float t = v * (1.0f - (1.0f - f) * s);
    switch(i) {
        case 0: return glm::vec3(v, t, p);
        case 1: return glm::vec3(q, v, p);
        case 2: return glm::vec3(p, v, t);
        case 3: return glm::vec3(p, q, v);
        case 4: return glm::vec3(t, p, v);
        default: return glm::vec3(v, p, q);
    }
}
}

/* kKerbalGreenMix is a LERP weight, not a scale: 0 = raw picked hue (candy),
   1 = everyone in one clone green. kKerbalHueArc keeps the draw short of the
   green's complement (~300 deg) where hue cancels toward grey; the chroma
   floor in tests/test_roster.cpp covers the rest. */
const float kKerbalGreenMix = 0.35f;
const float kKerbalHueArc = 0.8f;

/* Picks come from a Kronecker sequence (fractional parts of id times
   irrationals), so consecutive ids spread apart and the shade is reproducible
   from the id alone -- nothing to store. Sat/val bands keep suits clear of
   grey-concrete and neon; ids past ~2^51 collapse the fraction to zero. */
glm::vec3 kerbal_complexion(uint64_t id) {
    const double d = (double)id;
    auto unit = [](double x) { return x - std::floor(x); };   // 0..1
    const float hue = kKerbalHueArc * (float)unit(d * std::numbers::phi_v<double>);
    const float sat = 0.45f + 0.40f * (float)unit(d * std::numbers::sqrt2_v<double>);
    const float val = 0.55f + 0.30f * (float)unit(d * std::numbers::sqrt3_v<double>);
    const glm::vec3 pick = hsv_rgb(hue, sat, val);
    return pick * (1.0f - kKerbalGreenMix) + kKerbalBaseGreen * kKerbalGreenMix;
}

/* The tint turns the base-green skin into the complexion; off-green hues push one
   shader channel far above 1 and another below it. */
glm::vec3 kerbal_tint(uint64_t id) {
    return kerbal_complexion(id) / kKerbalBaseGreen;
}

const KerbalProfile *CrewRoster::byName(const std::string &name) const {
    for(const KerbalProfile &p : profiles) {
        if(p.name == name) { return &p; }
    }
    return nullptr;
}

CrewRoster load_crew_roster(const char *path) {
    std::ifstream f(path);
    if(!f.is_open()) {
        throw std::runtime_error(std::string("kerbals: cannot open ") + path);
    }
    nlohmann::json doc;
    try {
        doc = nlohmann::json::parse(f, nullptr, true);
    } catch(const std::exception &e) {
        throw std::runtime_error(std::string("kerbals: bad JSON in ") + path
                                 + std::string(": ") + e.what());
    }
    if(!doc.is_object() || !doc.contains("kerbals") || !doc["kerbals"].is_array()
       || doc["kerbals"].empty()) {
        throw std::runtime_error(std::string("kerbals: no kerbals in ") + path);
    }

    CrewRoster roster;
    const nlohmann::json &arr = doc["kerbals"];
    for(size_t i = 0; i < arr.size(); i++) {
        const nlohmann::json &pv = arr[i];
        if(!pv.is_object()) {
            throw std::runtime_error("kerbals: entry " + std::to_string(i)
                                     + " of " + path + " is not an object");
        }

        KerbalProfile p;
        /* Type-checked, not value(): a non-string "name" would otherwise raise
           nlohmann's type_error, which names neither the file nor the entry. */
        if(!pv.contains("name") || !pv["name"].is_string()) {
            throw std::runtime_error("kerbals: entry " + std::to_string(i)
                                     + " of " + path + ": \"name\" must be a string");
        }
        p.name = pv["name"].get<std::string>();
        if(p.name.empty()) {
            throw std::runtime_error("kerbals: entry " + std::to_string(i)
                                     + " of " + path + ": \"name\" is empty");
        }
        const std::string ctx = "kerbals: " + p.name + ": ";

        /* The id is explicit, not the row number: saves name these, so
           inserting or reordering rows must not re-point a save at another person. */
        if(!pv.contains("id") || !pv["id"].is_number_unsigned()
           || pv["id"].get<uint64_t>() == 0) {
            throw std::runtime_error(ctx + "\"id\" must be a positive integer");
        }
        p.id = pv["id"].get<uint64_t>();
        if(roster.find(p.id) != nullptr) {
            throw std::runtime_error(ctx + "duplicate id");
        }
        if(roster.byName(p.name) != nullptr) {
            throw std::runtime_error(ctx + "duplicate name");
        }

        // Absent = average; a roster entry that says nothing about a skill is
        // fine, one that says 0 or 9 is a typo.
        static const char *kSkillKeys[NumSkills] = { "piloting", "science",
                                                     "engineering" };
        for(int s = 0; s < NumSkills; s++) {
            if(!pv.contains(kSkillKeys[s])) { continue; }
            const nlohmann::json &sv = pv[kSkillKeys[s]];
            /* value(key, 3) would answer a typo with nlohmann's type_error
               instead of our message; a number too wide for int lands outside
               1..5 either way. */
            if(!sv.is_number_integer()) {
                throw std::runtime_error(ctx + std::string("\"") + kSkillKeys[s]
                                         + "\" must be an integer 1..5");
            }
            const long long v = sv.get<long long>();
            if(v < 1 || v > 5) {
                throw std::runtime_error(ctx + std::string("\"") + kSkillKeys[s]
                                         + "\" must be 1..5, got "
                                         + std::to_string(v));
            }
            p.skill[s] = (int)v;
        }
        roster.profiles.push_back(p);
    }
    return roster;
}

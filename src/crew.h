#pragma once

// crew.h -- the roster: the kerbals that EXIST, whether or not one is in the
// world. It is the CAST, not the world: mintCrewPool (part.h) turns each entry
// into a suit Part that OWNS its identity (Part::kerbal), and the roster
// carries no status -- launch/recover/death live in vehicle.cpp.

#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>

/* The skill scale. 1 = barely trained, 5 = the best in the business. */
enum Skill { SkillPiloting, SkillScience, SkillEngineering, NumSkills };

const char *skill_name(Skill s);

/* The skin is painted around one base green (kKerbalBaseGreen), so the complexion
   is derived from the roster id alone: stable for the life of a save with nothing
   to store. Id 0 is refused by the roster file (#394). */
glm::vec3 kerbal_complexion(uint64_t id);   // the fully lit suit color
glm::vec3 kerbal_tint(uint64_t id);         // what multiplies the texture to get it

/* The base green of the cucumber skin, matching KERBAL_RGB in
   utils/art/gen_kerbal.py; tests/test_roster.cpp pins this literal so the mirror
   cannot drift. The UI needs it for swatches (a table row has no texture). */
const glm::vec3 kKerbalBaseGreen = glm::vec3(60.0f, 200.0f, 60.0f) / 255.0f;

struct KerbalProfile {
    uint64_t id = 0;
    std::string name;
    int skill[NumSkills] = {3, 3, 3};

    glm::vec3 tint() const { return kerbal_tint(id); }
    /* The fully lit suit color: base green x tint. */
    glm::vec3 complexion() const { return kerbal_complexion(id); }
};

/* The cast list. `id` is stable for the life of a save (a suit's KerbalProfile
   copies it); `name` is unique because a kerbal's display name IS its roster name. */
struct CrewRoster {
    std::vector<KerbalProfile> profiles;

    const KerbalProfile *find(uint64_t id) const;
    const KerbalProfile *byName(const std::string &name) const;
};

/* Parse + validate the roster file (res/data/kerbals.json). Throws on any data
   bug. Deliberately stricter than the save reader (save.h CLAMPS an
   out-of-range skill): this file is ours, a save is user-editable input. */
CrewRoster load_crew_roster(const char *path);

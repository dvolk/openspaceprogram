// gameui_share.cpp -- the shared row/label helpers declared in gameui_share.h.
#include "gameui_share.h"

#include <cmath>

#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>   // glm::pi: the intake mouth's disc

#include "shipdef.h"   // PartDef: the part cards' physical rows
#include "uiinput.h"   // uiText: plain Text rows are invisible to --ui-list (#333)
#include "terrain.h"   // StaticBuilding (defined at terrain.h:655): driven(),
                       // isRunway(), display_name. buildings.h only forward declares.

// Calm at the decimal place callers print to: a wind of 0.04 m/s would otherwise
// print "0.0 m/s east" -- a zero wearing a direction (#727).
const char *windToward(double east, double north) {
    if(std::hypot(east, north) < 0.05) { return "calm"; }
    static const char *const kNames[] = {"east", "north-east", "north", "north-west",
                                         "west", "south-west", "south", "south-east"};
    int oct = (int)std::llround(glm::degrees(std::atan2(north, east)) / 45.0);
    return kNames[((oct % 8) + 8) % 8];
}

const char *siteKindTag(const StaticBuilding &p) {
    if(p.driven()) { return nullptr; }
    return p.isRunway() ? "runway" : "pad";
}

std::string siteRowLabel(const StaticBuilding &p) {
    const char *tag = siteKindTag(p);
    if(tag == nullptr) { return p.display_name; }
    return std::string("[") + tag + "] " + p.display_name;
}

void drawPartPhysique(const PartDef &def) {
    // uiText, not Text: plain Text rows are invisible to --ui-list (#333).
    uiText("Size: %.1fm dia x %.1fm", def.radius * 2.0, def.height);
    if(def.torque > 0.0) {
        // Rating is per drum and the housing says how many it holds (#593).
        uiText("Torque: %.0fN m%s (reaction wheel)", def.torque,
               def.wheel_axes == 3 ? " per drum x3" : "");
    }
    if(def.jet) {
        uiText("Jet: %.0fN static in 1.225 kg/m3 air, air-breathing"
               " (%.2fkg/s jet fuel there, intake %.2fm^2, %.0fm/s exhaust)",
               def.jet_fan_thrust, def.propellant_rate[(int)ResourceType::JetFuel],
               def.jet_intake_area, def.exhaust_velocity);
        // The mouth is what the single-stream burn law meters (#1207); past
        // exhaust_velocity thrust is zero, so the rating is the envelope.
        const double disc = glm::pi<double>() * def.radius * def.radius;
        if(def.jet_intake_area > 0.0) {
            uiText("Intake: mouth is %.0f%% of its %.2fm2 disc; thrust falls to nothing"
                   " at %.0fm/s", 100.0 * def.jet_intake_area / disc, disc,
                   def.exhaust_velocity);
        } else {
            uiText("Intake: none declared -- this jet's thrust does not come from air");
        }
    } else if(def.isThruster()) {
        uiText("Thrust: %.0fN (%.1fkg/s @ %.0fm/s)",
               def.fullThrust(), def.totalPropellantRate(), def.exhaust_velocity);
    } else if(def.propeller) {
        /* Rated in RATED air, like a jet's fan: a body's own sea level is not the rating
           (#630), and for a disc denser air is a better sky, not a broken one (#1605). */
        uiText("Prop: %.0fN static in 1.225 kg/m3 air, %.1fkW at the shaft, %.2fm^2 disc",
               def.prop_thrust, def.prop_shaft_power / 1000.0, def.prop_area);
    }
    if(const double act = def.powerActiveW(); act > 0.0) {
        uiText("Power: %.0f W while commanding (one drum at full demand)", act);
    }
    if(const double always = def.powerConstW(); always > 0.0) {
        uiText("Power: %.0f W constant (life support)", always);
    }
    if(const double gen = def.powerGenW(); gen > 0.0) {
        uiText("Power: +%.0f W generated", gen);
    }
}

int shade8(float v) {
    return (int)(glm::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

void shadeDot(ImDrawList *dl, const ImVec2 &c, float r, const glm::vec3 &comp) {
    dl->AddCircleFilled(c, r, IM_COL32(shade8(comp.r), shade8(comp.g),
                                       shade8(comp.b), 255));
    dl->AddCircle(c, r, IM_COL32(18, 20, 24, 255), 0, 1.5f);
}


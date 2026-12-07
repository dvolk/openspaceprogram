// gameui_share.cpp -- the shared row/label helpers declared in gameui_share.h.
#include "gameui_share.h"

#include <cmath>

#include <glm/glm.hpp>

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

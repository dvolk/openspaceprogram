// seatplan.h -- the VAB seat plan's pure rules, free of Game so the e2e hooks
// are unit tests instead. A seat plan is VabState::seatAssigns: one entry per
// named seat, the player's last word on the crew. Guarded by pruneSeatPlan and
// seatPlanProblem below.
#pragma once

#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

struct SeatAssign {
    std::string partId;
    int slot = 0;            // 0-based seat within the capsule
    uint64_t profileId = 0;  // roster id worn by the standing suit; 0 = empty
};

/* Drop assignments whose seat is no longer in the build; returns the number
   dropped. `hasSeat`: does (partId, slot) name a seat of the current build?
   `nameOf`: profile id -> display name ("" if unknown), for the log line.
   vabLaunch calls this BEFORE reading the plan, so a detach and a launch in
   the same frame cannot see a stale entry (#288, case 244). */
inline int pruneSeatPlan(std::vector<SeatAssign> &assigns,
                         const std::function<bool(const std::string &, int)> &hasSeat,
                         const std::function<std::string(uint64_t)> &nameOf) {
    int dropped = 0;
    for(size_t i = assigns.size(); i-- > 0; ) {
        const SeatAssign &a = assigns[i];
        if(hasSeat(a.partId, a.slot)) { continue; }
        const std::string who = nameOf(a.profileId);
        // Named HERE, per entry: a summary cannot say which of several parts
        // went, and naming one of them reads as blaming the wrong one.
        printf("[vab] dropped the seat plan for '%s'%s (it left the build)\n",
               a.partId.c_str(), who.empty() ? "" : (" '" + who + "'").c_str());
        fflush(stdout);
        assigns.erase(assigns.begin() + (std::ptrdiff_t)i);
        dropped++;
    }
    return dropped;
}

/* "" if every assignment can be honoured at launch; else why to refuse.
   `isStanding`: is this profile on the pad? `nameOf` as above (raw roster id
   when unknown). Checked BEFORE the ship exists: a half-launched ship with an
   unfillable seat beats a refusal the player can fix in the window. The window
   greys the double seat, so this is the backstop for a stale plan (case 237). */
inline std::string seatPlanProblem(const std::vector<SeatAssign> &assigns,
                                   const std::function<bool(uint64_t)> &isStanding,
                                   const std::function<std::string(uint64_t)> &nameOf) {
    for(const SeatAssign &a : assigns) {
        if(a.profileId == 0) { continue; }   // a chosen empty seat names nobody
        std::string who = nameOf(a.profileId);
        if(who.empty()) { who = "roster id " + std::to_string(a.profileId); }
        if(!isStanding(a.profileId)) { return "'" + who + "' is not at the launch pad"; }
        for(const SeatAssign &b : assigns) {
            if(&b == &a) { continue; }
            if(b.profileId == a.profileId) {
                return "'" + who + "' cannot sit in two seats";
            }
        }
    }
    return "";
}

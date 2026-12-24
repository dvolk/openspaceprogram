// flightlog.h -- the per-vessel flight journal (header-only pure C++).
// `observe` is the only writer (Vehicle::setSoi, the one SoI re-home site). On
// load it is restored BEFORE the placement's setSoi, so the mission history
// continues across save/load. Timestamps are sim-clock seconds (Game::time).

#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "science.h"   // Experiment (FlightSummary/EndingTally payloads, #1685 S4.8/3c)

struct FlightEvent {
    double t = 0.0;
    bool enter = true;   // false = left
    std::string body;
};

struct FlightLog {
    bool started = false;
    double start_t = 0.0;
    std::string start_body;   // SoI at begin ("" = none)
    std::string last_body;    // SoI after the most recent observe
    std::vector<FlightEvent> events;

    // First call starts the journal; a body change logs left/entered.
    // Same-body observes are free.
    void observe(double t, std::string_view body) {
        if(!started) {
            started = true;
            start_t = t;
            start_body = body;
            last_body = body;
            if(!body.empty()) {
                events.push_back(FlightEvent{start_t, true, std::string(body)});
            }
            return;
        }
        if(body == last_body) { return; }
        if(!last_body.empty()) {
            events.push_back(FlightEvent{t, false, last_body});
        }
        if(!body.empty()) {
            events.push_back(FlightEvent{t, true, std::string(body)});
        }
        last_body = body;
    }
};

/* The Flight Summary window payload, written by either ending of a flight. File-scope
   (#1685 S4.8/3c) so World's DiedEntry can hold one by value; was Game::FlightSummary. */
struct FlightSummary {
    std::string shipName;
    FlightLog log;
    double end_t = 0.0;
    int scienceGained = 0;
    int repeatScience = 0;
    std::vector<Experiment> newExperiments;
    /* #1553: this flight ended in an impact, not at the Runway. lost_speed is the closing
       speed that ended it; lostExperiments counts findings that went down with the hull;
       lostCrew the seats that walked home from it. */
    bool lost = false;
    double lost_speed = 0.0;
    int lostExperiments = 0;
    int lostCrew = 0;
};

/* What an ending leaves behind (#1558): the seats that walked home, what their pockets
   held at the moment the hull died, and everything that was aboard -- which a recovery
   banks and a wreck prints. A wreck's crew come home empty-handed. */
struct EndingTally {
    int crewHome = 0;
    int carried = 0;
    std::vector<Experiment> findings;
};

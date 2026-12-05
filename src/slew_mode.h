/* slew_mode.h -- which DIRECTION an autopilot hold points the nose at, and what
   each one is CALLED (#498: the enum, its names and its range live here so the
   word lists cannot drift). Its own header for the same reason as sas_policy.h:
   test_cli links cli.o alone, so the spellers must be inline here. */
#pragma once

#include <cstring>

/* Autopilot slew targets -- mutually exclusive (last one wins); the stick
   composes with them. Declared above ShipCmd because a ShipCmd now carries one. */
enum SlewMode {
    SlewNone = 0,
    SlewPrograde,
    SlewRetrograde,
    SlewRadialOut,   /* align nose away from the SOI body (radius vector) */
    SlewRadialIn,    /* align nose toward the SOI body */
    SlewNormal,      /* align nose with the orbital-plane normal (r x v) */
    SlewAntiNormal,  /* align nose against it */
    /* Steer at a direction a LAW named, rather than one the class invented (#606):
       resolved from the aim vector ShipCmd(Aim, dir) carries, because a guidance
       law can MEASURE a turn through pointingTo() but could not ASK for one --
       slewDemand()/slewTargetDir() are protected. */
    SlewFree,
    SlewKillRot,     /* kill the spin */
    /* The AIR's velocity rather than the conic's (#498): inside an atmosphere on
       a rotating body the conic's velocity is mostly the GROUND's own motion, so
       a conic prograde hold on a slow airframe never converges. These aim at the
       vector the forces use (airRelativeVel). Appended, never inserted: save.cpp
       stores the latched mode as an int. */
    SlewAirPrograde,
    SlewAirRetrograde
};

/* save.cpp stores the latched mode as an int: appending is safe, INSERTING silently
   relabels what an older save wrote (slewModeOk would still wave it through).
   test_authority pins one past the end; this pins where the end is. If this trips,
   an insert is almost certainly the bug -- if it really was an append, bump it and
   say which mode. */
static_assert((int)SlewAirRetrograde == 10,
              "SlewMode changed shape: append, never insert (a save stores these ints)");

/* One spelling of what a mode is CALLED (#616): the [slew] trace's mode= field and the
   line Game::select_vehicle prints when a mission parks were keeping separate word
   lists for the same state, which is how a log and the CHECK that reads it drift apart
   without anything noticing. Keep these words -- e2e cases match on them. */
inline const char *slewModeName(SlewMode m) {
    switch(m) {
        case SlewNone:       return "none";
        case SlewPrograde:   return "prograde";
        case SlewRetrograde: return "retrograde";
        case SlewRadialOut:  return "radial-out";
        case SlewRadialIn:   return "radial-in";
        case SlewNormal:     return "normal";
        case SlewAntiNormal: return "anti-normal";
        /* Named, not the fallback: an e2e CHECK on a free-aim law reads these rows,
           and a nameless row cannot be told apart from a construction bug (#606). */
        case SlewFree:       return "free";
        case SlewKillRot:    return "killrot";
        case SlewAirPrograde:   return "air-prograde";
        case SlewAirRetrograde: return "air-retrograde";
    }
    return "slew";   // an int outside the enum, which Command() cannot produce
}

/* Is an int read from OUTSIDE the sim a mode at all? The save loader's stored latch
   and restoreSlewRequest() both ask this, so it lives here rather than spelled twice
   against the last enumerator (which is what let the pair drift). */
inline bool slewModeOk(int m) {
    return m >= (int)SlewNone && m <= (int)SlewAirRetrograde;
}

/* The words --autopilot accepts, and the mode behind each (#498): ONE list consumed
   by both CLI::IsMember and main.cpp's parse. Deliberately NOT slewModeName()'s set:
   the trace says "killrot" while the flag says "kill-rot" and e2e pins both -- the
   two lists may differ but may not disagree about WHICH MODES EXIST. SlewNone and
   SlewFree are absent by design: the command line cannot carry a free latch's aim
   vector, and "none" is what no flag means. */
struct SlewModeWord {
    const char *word;   // null on the terminator row
    SlewMode mode;
};

inline const SlewModeWord *slewModeWords() {
    static const SlewModeWord words[] = {
        {"prograde", SlewPrograde},
        {"retrograde", SlewRetrograde},
        {"radial-out", SlewRadialOut},
        {"radial-in", SlewRadialIn},
        {"normal", SlewNormal},
        {"anti-normal", SlewAntiNormal},
        {"kill-rot", SlewKillRot},
        {"air-prograde", SlewAirPrograde},
        {"air-retrograde", SlewAirRetrograde},
        {nullptr, SlewNone},
    };
    return words;
}

/* CLI::IsMember has already narrowed the string to one of these words, so SlewNone
   here means a caller forgot to validate rather than meaning bad input. */
inline SlewMode slewModeFromWord(const char *w) {
    for(const SlewModeWord *mw = slewModeWords(); mw->word != nullptr; ++mw) {
        if(std::strcmp(mw->word, w) == 0) { return mw->mode; }
    }
    return SlewNone;
}

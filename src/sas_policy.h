/* sas_policy.h -- WHO GETS AN AXIS when the pilot's stick and a latched law ask
   for the same one (#425 D-2, #421): both arrive as demands on ONE vector per
   substep, so the policy is a control preference, not physics. Both ends are
   pinned (test_authority).
     SasStickOwnsAxis  DEFAULT. A held key takes its own axis away from the law
                       while held; a law whose error lies ALONG it is paused
                       until the key comes up.
     SasKeepsAsk       The law keeps its full demand and the two sum; what the
                       hardware cannot follow is lost from the top of the sum.
                       Kept so SAS can finish an interrupted maneuver.
   Its own header because three doors spell the choice (settings.json int,
   --sas-policy word, Settings combo); test_cli links cli.o alone, so the inline
   spellers must not live in vehicle.cpp. */
#pragma once
#include <cassert>
#include <string>

enum SasPolicy {
    SasStickOwnsAxis = 0,
    SasKeepsAsk = 1
};
/* settings.json's int and the Settings window's combo order are these values. */
static_assert(SasStickOwnsAxis == 0 && SasKeepsAsk == 1,
              "the combo's item order and settings.json's int are the enum values");

inline const char *sasPolicyName(SasPolicy p) {
    return (p == SasKeepsAsk) ? "keep" : "axis";
}

inline SasPolicy sasPolicyFromName(const std::string &n) {
    if(n == "keep") { return SasKeepsAsk; }
    /* Every speller validates before calling: --sas-policy through CLI::IsMember,
       settings.json as a range-checked int. Reaching here with anything else means
       a new caller forgot to validate. */
    assert(n == "axis" && "unknown sas policy name");
    return SasStickOwnsAxis;
}

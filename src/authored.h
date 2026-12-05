/* THE ONE SPELLING OF "NOBODY SOURCED THIS" (#726, #729). Absence is a NEGATIVE
   sentinel no legal value can collide with, and the loader refuses to author one.
   Every per-field "natural zero" is a READING, not a blank (albedo 0.0 absorbs
   everything; even_share 1.0 claims "no swing"), so there is no default behind any
   field. The readout half of the law (#727): absent renders as an em-dash. */

#pragma once

/* [dimensionless] Share of incident starlight reflected back to space. Legal range [0,1)
   (system.cpp's loader bound), so -1 is unreachable from a file. 0.0 is not a blank, it
   is an absorber -- the hottest case in the game. */
inline constexpr double kAlbedoUnauthored = -1.0;
inline bool albedoAuthored(double a) { return a >= 0.0; }

/* [K] Surface/effective temperature -- for a star, the photospheric T behind the system's
   insolation. Feeding the sentinel to starLuminosity (fourth power, asserts non-negative)
   crashes rather than dashes, hence the guard at the one composition site (system.cpp).
   NOT drag.h's airTemperature 0.0-for-VACUUM. The predicate treats a stated 0.0 as absent. */
inline constexpr double kThermalUnauthored = -1.0;      // [K] not 0.0
inline bool thermalAuthored(double t_K) { return t_K > 0.0; }

/* [1] Even share of the surface swing's law (src/groundtemp.h). No defensible fallback for
   absence: 1.0 prints Venus's answer for Mercury, 0.0 invents a swing no source stated.
   Absence DASHES. */
inline constexpr double kEvenShareUnauthored = -1.0;
inline bool evenShareAuthored(double f) { return f >= 0.0; }

/* [phase radians] How far the ground's temperature lags the star's light (#794): 0 is
   instantaneous, one rotation is 2*pi. Sentinel, not absence-as-0.0: a stated 0.0 ("peaks
   at noon") is a fact. kLagTauMaxPhase guards a units mistake (hours vs radians), and an
   ACTIVE lag (tau > 0) must carry lag_tau_src so the unit is unassumable; stated 0.0 exempt. */
inline constexpr double kLagTauUnauthored = -1.0;
inline constexpr double kLagTauMaxPhase = 1e4;
/* [phase rad] What groundtemp.h's closed form is ASSERTED against -- numerics, not worlds.
   Above the authored bound on purpose: the loader says no (naming the unit), not a row. */
inline constexpr double kLagTauRowCeil = 1e6;
static_assert(kLagTauMaxPhase <= kLagTauRowCeil,
              "the loader would accept a tau the row refuses to solve");
inline bool lagTauAuthored(double t) { return t >= 0.0; }
/* Whether any work follows: sentinel and stated 0.0 both mean "tracks the light" (one
   fact, #636). The readout asks whether a lag was stated at all, and dashes. */
inline bool lagTauActive(double t) { return t > 0.0; }

/* [1] How far the air nearest the ground follows the ground's temperature (#724 rung D,
   drag.h/groundtemp.h). Absence = NO coupling (air keeps its authored profile), the
   conservative default. 0.0 is a legal READING ("the air does not follow" is a fact), so
   the sentinel is the negative again. */
inline constexpr double kFollowUnauthored = -1.0;
inline bool followAuthored(double k) { return k >= 0.0; }
/* Whether ANY work follows: sentinel and stated 0.0 both mean "nothing to compute" (one
   fact, #636). The readout asks whether a position was stated at all, and dashes. */
inline bool followActive(double k) { return k > 0.0; }

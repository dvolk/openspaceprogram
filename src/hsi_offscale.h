// hsi_offscale.h -- how far past full scale an HSI needle is, and the latch that stops the
// off-scale mark blinking there (#1255, #1272). Split out of hsi.h (#1424): game.h carries two
// OffScale members, so every TU that includes game.h was compiling the whole heading-and-landing
// instrument -- measure(), gateLadder(), the string tables -- to reach this struct. The card's
// figures stay in hsi.h; this header is the mark's memory and nothing else.
//
// Off scale (#1255): the bar is on its box's edge because it was CLAMPED there, not because the
// error is that size -- on a real CDI full-scale deflection is itself the signal. chevronCount is
// the whole mark law (0 = no mark, n = n chevrons outside the box); [hsi] logs oslax=/osgly= and
// osln=/osgn= so a case pins the mark, not pixels. Strictly past full scale: at exactly 1.0 the
// bar is legitimately on the edge. PRECONDITION: about the two angles only -- a Read that
// measured no strip still carries pathDeg 0, which reads off-scale; gate on the verdict first.
//
// One chevron per doubling of the error past full scale (log, not one-per-scale: 63 deg off is
// 31.5 localizer scales), capped at 4 -- what the card has room for before the cardinal letters,
// and a dragged-smaller window fits fewer (the painter caps too). The count lives HERE, not the
// painter, so tests/test_hsi.cpp pins it.
//
// #1272: where the off-scale mark lets go. Entering stays at chevronCount's own edge; leaving
// happens a tenth back inside it -- a band, so the mark does not blink at the control loop's
// period while hand-flying ON the edge. A fraction of the scale, not an angle: one law serves
// both axes. chevronCount answers "how off scale is THIS reading" frame by frame and must stay
// latch-free; the instrument is what remembers. Deliberately not a filter: leaving the band
// changes the mark on the frame it arrives, and the count keeps following deflection.
#pragma once

#include <algorithm>  // min: the chevron cap; max: one is the floor while latched
#include <cmath>

namespace hsi {

inline int chevronCount(double deflection) {
    const double d = std::fabs(deflection);
    if(d <= 1.0) { return 0; }
    return std::min(4, 1 + (int)std::floor(std::log2(d)));
}

inline constexpr double kOffScaleReleaseFrac = 0.9;

struct OffScale {
    bool out = false;
    void reset() { out = false; }
    /* While latched but no longer past the line, the count floors at one: the claim
       is "past the edge", and one is the smallest honest version of it. */
    int mark(double defl) {
        const double d = std::fabs(defl);
        if(!out) { out = d > 1.0; }
        else if(d <= kOffScaleReleaseFrac) { out = false; }
        if(!out) { return 0; }
        return std::max(1, chevronCount(defl));
    }
};

}  // namespace hsi

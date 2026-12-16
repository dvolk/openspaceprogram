#pragma once
#include <algorithm>
#include <cassert>
#include <cmath>

/* --look-hist (#1506): the coarse scene witness the e2e harness can read -- means of two
   bands of a painted frame's ROWS, never of colour bands, because every colour test files
   a dusk dome as ground (the law and the numbers live in docs/terrain-quality.md). */

// How much of the frame each band takes. Both bands must stay inside the frame.
inline constexpr double kLookBandFrac = 0.25;

struct LookBands {
    double sky = 0.0;          // mean luma of the top band
    double ground = 0.0;       // mean luma of the bottom band
    double sd = 0.0;           // its spread: level without structure reads 0
    double above_black = 0.0;  // % of the band not sitting on #000000
};

/* bgra is a glReadPixels buffer, so row 0 is the BOTTOM of the frame and the sky is
   the last rows. Luma is BT.601 rounded to 8 bits, which is what the appearance rig
   weighs when it opens the same frame as a PNG. */
inline LookBands lookBands(const unsigned char *bgra, int w, int h,
                           double frac = kLookBandFrac) {
    assert(w > 0 && h > 0 && frac > 0.0 && frac <= 0.5);
    const int n = int(h * frac);
    const double gn = double(w) * n;
    LookBands b;
    double ssum = 0.0, gsum = 0.0, gsq = 0.0;
    long above = 0;

    for(int j = 0; j < n; ++j) {   // bottom band
        const unsigned char *row = bgra + size_t(w) * j * 4;
        for(int i = 0; i < w; ++i) {
            const double y = std::round(0.299 * row[i * 4 + 2]
                                      + 0.587 * row[i * 4 + 1]
                                      + 0.114 * row[i * 4 + 0]);
            gsum += y;
            gsq += y * y;
            if(y > 0.0) { ++above; }
        }
    }
    for(int j = h - n; j < h; ++j) {   // top band
        const unsigned char *row = bgra + size_t(w) * j * 4;
        for(int i = 0; i < w; ++i) {
            ssum += std::round(0.299 * row[i * 4 + 2]
                             + 0.587 * row[i * 4 + 1]
                             + 0.114 * row[i * 4 + 0]);
        }
    }

    b.sky = ssum / gn;
    b.ground = gsum / gn;
    b.sd = std::sqrt(std::max(0.0, gsq / gn - b.ground * b.ground));
    b.above_black = 100.0 * double(above) / gn;
    return b;
}

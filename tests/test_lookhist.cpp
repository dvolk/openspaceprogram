//
// src/lookhist.h (header-only, no GL): the band law behind --look-hist (#1506).
//
//   The witness weighs two bands of a painted frame's ROWS -- the top quarter as sky, the
//   bottom quarter as ground -- because no colour test can tell a dusk dome from ground:
//   toward the star the dome is red-dominant (RGB 53.5/42.9/39.5 measured), away from it the
//   dome is under 90 luma, so both colour spells file dusk sky as ground and the band that
//   was supposed to catch a black plane measured the plane and the sky as one number.
//
//   What is pinned here, in the order that broke or nearly broke:
//     - orientation. glReadPixels hands back row 0 at the BOTTOM of the frame, so the sky
//       band is the LAST rows. A law that reads the first rows as sky reports a lit ground
//       and a black sky as the reverse, which is the exact symptom (#1589) this bed exists
//       to watch.
//     - that only the outer quarters count, so a bright horizon strip belongs to neither.
//     - luma is BT.601 ROUNDED to 8 bits. The unrounded form calls a pixel with luma 0.299
//       "above #000000"; the frame the appearance rig opens has already rounded it to zero,
//       and the two numbers have to mean the same thing or the bed and the rig disagree.
//     - sd separates a level from structure: one flat value has sd 0 however bright it is,
//       which is what a dusk ground that has light but no features looks like.
//
// Build & run (from repo root) -- also part of `make test`:
//   make test_lookhist
//

#include "tchecks.h"
#include "lookhist.h"

#include <vector>

// A frame of BGRA as glReadPixels returns it: row 0 is the bottom of the image.
static std::vector<unsigned char> frame(int w, int h, unsigned char b, unsigned char g,
                                        unsigned char r) {
    std::vector<unsigned char> px(size_t(w) * h * 4);
    for(auto &v : px) { v = 0; }
    for(size_t i = 0; i < px.size() / 4; ++i) {
        px[i * 4 + 0] = b;
        px[i * 4 + 1] = g;
        px[i * 4 + 2] = r;
    }
    return px;
}

// Paint one band of BUFFER rows (counting from the bottom) a different value.
static void paint(std::vector<unsigned char> &px, int w, int h, int row_lo, int row_hi,
                  unsigned char v) {
    for(int j = row_lo; j < row_hi; ++j) {
        for(int i = 0; i < w; ++i) {
            const size_t p = (size_t(j) * w + i) * 4;
            px[p] = px[p + 1] = px[p + 2] = v;
        }
    }
}

static void test_the_sky_band_is_the_last_rows() {
    const int w = 8, h = 100;
    // Bottom rows lit, top rows black: on screen that is a glowing GROUND under a
    // black sky, and the row must say so rather than the other way round.
    auto down = frame(w, h, 200, 200, 200);
    paint(down, w, h, 50, 100, 0);
    const LookBands a = lookBands(down.data(), w, h);
    CHECK_NEAR(a.sky, 0.0, 1e-9, "the top of the screen is the sky band");
    CHECK_NEAR(a.ground, 200.0, 1e-9, "the bottom of the screen is the ground band");

    auto up = frame(w, h, 0, 0, 0);
    paint(up, w, h, 75, 100, 200);
    const LookBands c = lookBands(up.data(), w, h);
    CHECK_NEAR(c.sky, 200.0, 1e-9, "and the same law reads a lit sky the right way up");
    CHECK_NEAR(c.ground, 0.0, 1e-9, "over a black plane");
    CHECK_NEAR(c.above_black, 0.0, 1e-9, "a band of #000000 is 0% above black");
}

static void test_only_the_outer_quarters_count() {
    const int w = 8, h = 100;
    // frac 0.25 takes rows 0..24 and 75..99 of the buffer. A strip in the middle --
    // where a horizon glow lives -- belongs to neither band.
    auto px = frame(w, h, 0, 0, 0);
    paint(px, w, h, 40, 60, 255);
    const LookBands b = lookBands(px.data(), w, h);
    CHECK_NEAR(b.sky, 0.0, 1e-9, "a middle strip is not sky");
    CHECK_NEAR(b.ground, 0.0, 1e-9, "and not ground");
}

static void test_luma_rounds_the_way_the_png_does() {
    const int w = 8, h = 100;
    // Pure red: BT.601 gives 76.245, and the 8-bit frame the rig opens says 76.
    auto red = frame(w, h, 0, 0, 255);
    const LookBands r = lookBands(red.data(), w, h);
    CHECK_NEAR(r.sky, 76.0, 1e-9, "pure red weighs 76, the rounded BT.601 weight");

    // One red channel step: 0.299 unrounded, 0 in the frame. Calling that "above
    // #000000" would report a black band as lit.
    auto dim = frame(w, h, 0, 0, 1);
    const LookBands d = lookBands(dim.data(), w, h);
    CHECK_NEAR(d.ground, 0.0, 1e-9, "one channel step weighs nothing");
    CHECK_NEAR(d.above_black, 0.0, 1e-9, "and is not counted as off black");

    // 4 red steps round to 1, which is off black.
    auto off = frame(w, h, 0, 0, 4);
    const LookBands o = lookBands(off.data(), w, h);
    CHECK_NEAR(o.ground, 1.0, 1e-9, "four channel steps round to one luma step");
    CHECK_NEAR(o.above_black, 100.0, 1e-9, "which counts as off black");
}

static void test_sd_separates_level_from_structure() {
    const int w = 8, h = 100;
    auto flat = frame(w, h, 150, 150, 150);
    const LookBands f = lookBands(flat.data(), w, h);
    CHECK_NEAR(f.ground, 150.0, 1e-9, "a flat band keeps its level");
    CHECK_NEAR(f.sd, 0.0, 1e-9, "with no spread, however bright");

    // Half the ground pixels 100, half 200: mean 150, sd 50.
    auto split = frame(w, h, 0, 0, 0);
    for(int j = 0; j < 25; ++j) {
        for(int i = 0; i < w; ++i) {
            const unsigned char v = (i % 2) ? 200 : 100;
            const size_t p = (size_t(j) * w + i) * 4;
            split[p] = split[p + 1] = split[p + 2] = v;
        }
    }
    const LookBands s = lookBands(split.data(), w, h);
    CHECK_NEAR(s.ground, 150.0, 1e-9, "two levels average between them");
    CHECK_NEAR(s.sd, 50.0, 1e-9, "and the spread is what says there is structure");
}

int main() {
    test_the_sky_band_is_the_last_rows();
    test_only_the_outer_quarters_count();
    test_luma_rounds_the_way_the_png_does();
    test_sd_separates_level_from_structure();
    printf("test_lookhist: %d checks, %d red\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

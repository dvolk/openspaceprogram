//
// src/angmath.h (header-only pure math): the one bounded-ratio spelling --
// acosUnit/asinUnit -- pinned so its job stays narrow and the NaN law stays
// written down (#622).
//
//   acosUnit clamps for FP DRIFT and nothing else: acosUnit of a cosine that landed
//   one ulp past 1 is 0 deg, not NaN, and one past -1 is 180 deg, not NaN. An
//   unclamped acos at those inputs poisons a window ("-nan deg") or a rotation.
//
//   asinUnit is the same law on the other inverse (the navball's pitch, the sun's
//   limb, equirect's latitude), and the two are pinned against each other: they are
//   complements, so one being the wrong inverse cannot hide behind the other.
//
//   One law, both widths (#1416): float answers float, so equirect.h's float side
//   uses asinUnit instead of a private clamp+asin.
//
//   It is NOT a guard, and this pins that too: a NaN cosine comes back NaN -- never
//   0, never pi, never the confident end of acos' range. glm::clamp is
//   min(max(x,lo),hi) and std::clamp is the same comparison shape; every relational
//   test against NaN is false, so it walks through. (An infinity IS caught, because
//   those comparisons really do hold -- the contrast is the point.)
//
//   And the trap the door guards exist for: one comparison after acosUnit turns a
//   NaN into the most confident number in the range. std::max(0.0, NaN) is 0.0, so
//   cos(max(0.0, NaN)) is 1.0 -- "all of your thrust, along nothing"
//   (availableAccelAlong answers that at its own door, pinned in test_thrust.cpp).
//   Pinned here so nobody deletes the door guard as redundant.
//
// Build & run (from repo root) -- also part of `make test`:
//   see the test: rule in the Makefile.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <type_traits>

#include "angmath.h"
#include "tchecks.h"

/* --- what the clamp is FOR: fp drift, one ulp at a time --------------------- */
static void test_drift_and_range() {
    printf("== a cosine just past the valid range ==\n");
    const double one_up = std::nextafter(1.0, 2.0);    // 1 + 1 ulp: a real dot result
    const double one_dn = std::nextafter(-1.0, -2.0);
    CHECK_TRUE(one_up > 1.0, "the bed input really is out of acos' domain");
    CHECK_TRUE(one_dn < -1.0, "and its mirror is too");
    CHECK_TRUE(std::isnan(std::acos(one_up)),
               "unclamped, that input is a NaN -- which is the bug being clamped");
    CHECK_REL(acosUnit(one_up), 0.0, 0.0, "one ulp past 1 reads 0 deg");
    CHECK_REL(acosUnit(one_dn), std::numbers::pi, 0.0, "one ulp past -1 reads 180 deg");
    CHECK_REL(acosUnit(2.0), 0.0, 0.0, "so does a cosine that is simply out of range");
    CHECK_REL(acosUnit(-2.0), std::numbers::pi, 0.0, "and its mirror");
    /* An infinity is out of range and comparisons DO hold on it, so it clamps. The
       contrast with NaN below is the whole of #622. */
    const double inf = std::numeric_limits<double>::infinity();
    CHECK_REL(acosUnit(inf), 0.0, 0.0, "an infinite cosine clamps to 0 deg");
    CHECK_REL(acosUnit(-inf), std::numbers::pi, 0.0, "and to 180 on the other side");
}

/* --- the function is the one it claims to be --------------------------------- */
static void test_the_angle_itself() {
    printf("== the angle, not its complement or its sine ==\n");
    const double pi = std::numbers::pi;
    CHECK_REL(acosUnit(1.0), 0.0, 0.0, "cos 1 -> 0");
    CHECK_REL(acosUnit(0.0), pi / 2.0, 1e-12, "cos 0 -> 90 deg");
    CHECK_REL(acosUnit(0.5), pi / 3.0, 1e-12, "cos 0.5 -> 60 deg");
    CHECK_REL(acosUnit(-0.5), 2.0 * pi / 3.0, 1e-12, "cos -0.5 -> 120 deg");
    CHECK_REL(acosUnit(-1.0), pi, 0.0, "cos -1 -> 180 deg");
    for(const double x : {0.3, -0.7, 0.999999}) {
        CHECK_REL(std::cos(acosUnit(x)), x, 1e-12, "cos(acosUnit(x)) round-trips in range");
    }
    /* Monotone: a smaller cosine is a bigger angle, so a sign slip is visible. */
    CHECK_TRUE(acosUnit(0.9) < acosUnit(0.1), "the angle rises as the cosine falls");
    CHECK_TRUE(acosUnit(0.1) < acosUnit(-0.1), "and keeps rising across zero");
    CHECK_TRUE(acosUnit(-0.1) < acosUnit(-0.9), "and keeps rising into the negatives");
}

/* --- the sine twin, same law -------------------------------------------------- */
static void test_the_sine_twin() {
    printf("== asinUnit: the same law, the other inverse ==\n");
    const double pi = std::numbers::pi;
    CHECK_REL(asinUnit(std::nextafter(1.0, 2.0)), pi / 2.0, 1e-12,
               "one ulp past 1 reads 90 deg, not NaN (render.cpp's navball pitch)");
    CHECK_REL(asinUnit(std::nextafter(-1.0, -2.0)), -pi / 2.0, 1e-12, "and -90 on the mirror");
    CHECK_REL(asinUnit(0.0), 0.0, 0.0, "sin 0 -> 0");
    CHECK_REL(asinUnit(0.5), pi / 6.0, 1e-12, "sin 0.5 -> 30 deg");
    CHECK_REL(asinUnit(-0.5), -pi / 6.0, 1e-12, "sin -0.5 -> -30 deg");
    for(const double x : {0.3, -0.7, 0.999999}) {
        /* Complements: catches one of the two being the wrong inverse while the
           other still looks right. */
        CHECK_REL(acosUnit(x) + asinUnit(x), pi / 2.0, 1e-12,
                   "acosUnit(x) and asinUnit(x) make a right angle");
    }
    CHECK_TRUE(asinUnit(-0.9) < asinUnit(0.1), "asin rises with its argument as acos falls");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK_TRUE(std::isnan(asinUnit(nan)), "and the NaN law is the same one");
}

/* --- the same law at float width (#1416) ------------------------------------- */
static void test_one_law_both_widths() {
    printf("== the pair at float width ==\n");
    /* Types before values: the old float delete existed to stop a silent widening,
       and a float caller quietly handed a double is that same bug back. */
    static_assert(std::is_same_v<decltype(asinUnit(0.5f)), float>);
    static_assert(std::is_same_v<decltype(acosUnit(0.5f)), float>);
    const float pif = (float)std::numbers::pi;
    const float one_up = std::nextafter(1.0f, 2.0f);
    CHECK_TRUE(one_up > 1.0f, "a float dot lands past 1 just like a double one");
    CHECK_TRUE(std::isnan(std::asin(one_up)), "and unclamped it is a NaN just the same");
    CHECK_REL(asinUnit(one_up), pif / 2.0f, 1e-6, "clamped, 90 deg");
    CHECK_REL(asinUnit(-one_up), -pif / 2.0f, 1e-6, "and -90 on the mirror");
    CHECK_REL(acosUnit(one_up), 0.0f, 0.0, "acosUnit reads 0 deg, not NaN");
    for(const float x : {0.3f, -0.7f, 0.999999f}) {
        CHECK_REL(acosUnit(x) + asinUnit(x), pif / 2.0f, 1e-6,
                  "still complements at float width");
    }
    const float nanf = std::numeric_limits<float>::quiet_NaN();
    CHECK_TRUE(std::isnan(asinUnit(nanf)), "the NaN law is the same law at both widths");
}

/* --- what the clamp is NOT: a guard ----------------------------------------- */
static void test_a_nan_walks_through() {
    printf("== the clamp cannot see a NaN ==\n");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK_TRUE(std::isnan(acosUnit(nan)),
               "a NaN cosine stays a NaN: the clamp is not a guard");
    CHECK_TRUE(std::isnan(acosUnit(nan + 1.0)), "arithmetic does not rescue it either");
    /* The snapping shape angmath.h warns about, pinned so the warning names
       something real: IEEE fmax/fmin return the NON-NaN operand, so THOSE would
       put a NaN at an end of acos' range. A hand-written (c < -1 ? -1 : ...)
       clamp does not -- NaN fails both comparisons -- and the mutation battery
       shows the pin set cannot tell that spelling from std::clamp, correctly. */
    CHECK_REL(std::fmax(nan, -1.0), -1.0, 0.0, "std::fmax would rescue a NaN, which is why it stays out of acosUnit");
    CHECK_TRUE(!std::isnan(acosUnit(0.0)), "the finite neighbour of that NaN is fine");
}

/* --- and one step later, the NaN becomes confidence -------------------------- */
static void test_the_laundering_step() {
    printf("== why the door guard is not redundant ==\n");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    /* availableAccelAlong()'s shape: cos(max(0, off - cone)). std::max keeps its
       first argument unless the second is strictly greater, and nothing is greater
       than NaN, so the NaN angle becomes 0 rad, i.e. "the ask is dead ahead". */
    CHECK_REL(std::cos(std::max(0.0, acosUnit(nan) - 0.0)), 1.0, 0.0,
               "std::max(0.0, NaN) is 0.0, so the share reads 1.0: full thrust along nothing");
    CHECK_TRUE(!(std::fabs(nan) > 1.0),
               "and a range gate waves a NaN through too: fabs(NaN) > 1 is false");
    CHECK_TRUE(!(acosUnit(nan) < 1e-9),
               "so the fail-closed spellings are !(a < b) / isfinite, at the door");
}

int main() {
    test_drift_and_range();
    test_the_angle_itself();
    test_the_sine_twin();
    test_one_law_both_widths();
    test_a_nan_walks_through();
    test_the_laundering_step();
    printf("test_angmath: %d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}

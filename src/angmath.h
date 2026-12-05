// angmath.h -- the one spelling of "an inverse trig of a bounded ratio", and the
// NaN law that makes having a spelling worth anything (#622). Header-only pure math.

#pragma once

#include <algorithm>
#include <cmath>

/* acosUnit(cosine) / asinUnit(ratio): the inverse trig of a bounded ratio.
   THE CLAMP IS FOR FP DRIFT ONLY -- a dot of unit vectors can land at
   1 + 1e-16 and acos of that is a NaN that poisons a rotation. It is NOT a NaN
   guard: every relational test against NaN is false, so a NaN walks through and
   stays visibly broken. What turns that into a confident wrong answer is the
   step AFTER: std::max(0.0, NaN) is 0.0, and std::abs(NaN) > 1.0 is false.
   FAIL CLOSED AT THE DOOR: gate on !(x > 0.0) or !std::isfinite(x) BEFORE the
   ratio is ever formed, and make the closed answer the small one. THESE TAKE A
   RATIO, NOT A VECTOR -- nothing normalises, so normalise (or refuse) at the
   door. Where out-of-domain is not drift, assert the precondition at the site.
   Float is DELETED, not widened: a silent promotion moves bits two lines from
   where the author meant them. */
inline double acosUnit(double c) { return std::acos(std::clamp(c, -1.0, 1.0)); }
inline double asinUnit(double s) { return std::asin(std::clamp(s, -1.0, 1.0)); }
inline double acosUnit(float) = delete;
inline double asinUnit(float) = delete;

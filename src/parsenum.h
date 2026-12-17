#pragma once
#include <charconv>
#include <cmath>
#include <string>

/* For the spec-style dials (NAME,a,b split by hand): the WHOLE string parses, so trailing
   junk is a refusal, not a leading prefix. Plain scalars go through CLI11, and env knobs
   keep their own tolerance (#1639). */
inline bool parseNum(const std::string &txt, double *out) {
    double v = 0.0;
    const char *b = txt.data();
    const std::from_chars_result r = std::from_chars(b, b + txt.size(), v);
    if(r.ec != std::errc() || r.ptr != b + txt.size() || !std::isfinite(v)) { return false; }
    *out = v;
    return true;
}

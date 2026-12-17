#pragma once
#include <charconv>
#include <cmath>
#include <string>

/* Values typed on a command line parse with from_chars, not strtod: strtod follows
   LC_NUMERIC, so "Mars,3.5" splits somewhere else in a European locale (#1639). The WHOLE
   string must parse -- trailing junk or a non-finite result is false, never a quiet 0. */
inline bool parseNum(const std::string &txt, double *out) {
    double v = 0.0;
    const char *b = txt.data();
    const std::from_chars_result r = std::from_chars(b, b + txt.size(), v);
    if(r.ec != std::errc() || r.ptr != b + txt.size() || !std::isfinite(v)) { return false; }
    *out = v;
    return true;
}

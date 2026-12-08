// fmt.h -- UI formatting helpers: header-only, buffer-fill (the no-alloc
// guarantee is by construction). For HUMAN readouts; instrument logs stay raw
// SI for the e2e CHECK harness.

#pragma once

#include <cstddef>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>

// A distance with a human-readable unit (m / km / Mm / Gm / AU / ly); sign kept.
inline char *fmt_dist(double meters, char *buf, size_t n) {
    const double a = meters < 0.0 ? -meters : meters;
    const char *unit;
    double v;
    if(a < 1e3)                { v = meters;                     unit = "m";  }
    else if(a < 1e6)           { v = meters / 1e3;               unit = "km"; }
    else if(a < 1e9)           { v = meters / 1e6;               unit = "Mm"; }
    else if(a < 1e12)          { v = meters / 1e9;               unit = "Gm"; }
    else if(a < 1e16)          { v = meters / 1.495978707e11;    unit = "AU"; }
    else                       { v = meters / 9.4607304725808e15; unit = "ly"; }
    snprintf(buf, n, "%.1f %s", v, unit);
    return buf;
}

// A speed: km/s above 1 km/s; below that m/s, with mm/s and 1e-5 m/s rungs for
// metre-class asteroids whose escape velocity IS the interesting number (a
// "0 m/s" row reads as no gravity). The m/s tier splits at 10 so "%.0f" does
// not spend all its digits on the whole part.
inline char *fmt_speed(double m_s, char *buf, size_t n) {
    const double a = m_s < 0.0 ? -m_s : m_s;
    if(!(a > 0.0))      { snprintf(buf, n, a == 0.0 ? "0 m/s" : "-"); }
    else if(a < 1e-5)   { snprintf(buf, n, "%.2e m/s", m_s); }
    else if(a < 1e-1)   { snprintf(buf, n, "%.2f mm/s", m_s * 1e3); }
    else if(a < 1e1)    { snprintf(buf, n, "%.2f m/s", m_s); }
    else if(a < 1e3)    { snprintf(buf, n, "%.0f m/s", m_s); }
    else                { snprintf(buf, n, "%.2f km/s", m_s / 1e3); }
    return buf;
}

// A surface gravity: mm/s2 rungs below 0.1 m/s2 (fixed "%.2f" printed every
// small moon as "0.00", which reads as no gravity), scientific below 1e-5 mm
// (needs three digits) and above 1e6 (keeps the ladder inside the 32-char
// buffers every call site passes). NaN prints "-" not "0": "no gravity" is a
// fact about a world, "-" is a bug in this program.
inline char *fmt_accel(double m_s2, char *buf, size_t n) {
    const double a = m_s2 < 0.0 ? -m_s2 : m_s2;
    if(!(a > 0.0))      { snprintf(buf, n, a == 0.0 ? "0 m/s2" : "-"); }
    else if(a < 1e-5)   { snprintf(buf, n, "%.2e m/s2", m_s2); }
    else if(a < 1e-1)   { snprintf(buf, n, "%.2f mm/s2", m_s2 * 1e3); }
    else if(a < 1e6)    { snprintf(buf, n, "%.2f m/s2", m_s2); }
    else                { snprintf(buf, n, "%.2e m/s2", m_s2); }
    return buf;
}

// An angle in degrees (internal angles are radians).
inline char *fmt_deg(double radians, char *buf, size_t n) {
    snprintf(buf, n, "%.2f deg", radians * 180.0 / std::numbers::pi);
    return buf;
}

// A mass in scientific notation: a fixed unit ladder never reads well across
// body classes.
inline char *fmt_mass(double kg, char *buf, size_t n) {
    snprintf(buf, n, "%.3e kg", kg);
    return buf;
}

// "1d 04:03:02" or "04:03:02" — ToF / orbit-period readouts.
// long long, not int: interstellar ToFs exceed INT_MAX days (UB cast).
inline char *fmt_time(double s, char *buf, size_t n) {
    if(s < 0.0) { s = 0.0; }
    // Round once, then split from an integer. Per-field truncation printed Earth's
    // measured solar day (86399.9999999998 s, #1356) as "23:59:59".
    const long long t = std::llround(s);
    const long long d = t / 86400;
    const long long h = (t / 3600) % 24;
    const long long m = (t / 60) % 60;
    const long long sec = t % 60;
    if(d > 0) { snprintf(buf, n, "%lldd %02lld:%02lld:%02lld", d, h, m, sec); }
    else     { snprintf(buf, n, "%02lld:%02lld:%02lld", h, m, sec); }
    return buf;
}

/* Case-insensitive matching for the Save/Load and VAB name filters and the
   --surfmap-map / --window-mode arguments. Explicit ASCII, not std::tolower: the
   locale would make a typed needle disagree with the name on disk outside ASCII. */
inline std::string lowerCase(const std::string &s) {
    std::string out = s;
    for(char &c : out) {
        if(c >= 'A' && c <= 'Z') { c = (char)(c - 'A' + 'a'); }
    }
    return out;
}

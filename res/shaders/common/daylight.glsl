// The day gate, in one place (#1624). sunAlt is the star's elevation in dot units
// (degrees = asin); light this far under the horizon still counts as day.
// #1589 was two of these disagreeing: the dome's glow reaches sunAlt -0.25 while a
// ramp closing at -0.08 stopped lighting the ground seven degrees higher. Where the
// numbers differ between programs they are now arguments, not new laws.
float skyRamp(float sunAlt, float below, float above) {
    return smoothstep(-below, above, sunAlt);
}

// The dome's own day: atmosphereShader, and the haze that tints toward it.
float skyDay(float sunAlt) { return skyRamp(sunAlt, 0.08, 0.22); }

// The dome's after-sunset glow: zero at sunAlt -0.25, full by -0.0.
float domeGlow(float sunAlt) { return clamp(sunAlt * 2.0 + 0.5, 0.0, 1.0); }

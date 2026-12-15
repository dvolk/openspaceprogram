// Sea-wave normals, shared by the two sea paths so they cannot drift apart
// (#1585): oceanShader.fs draws a Mesh body's ocean shell, terrainShader.fs draws
// a Flat sea as painted terrain. Body-space, so the pattern turns with the planet.
//
// Normalized so a caller's multiplier IS the slope it asks for (m of tilt per m of
// sea). Raw, this field's |wn| rms is 0.865, and the two paths multiplied it by
// numbers 20x apart: one "wave 0.8" was a 41 degree sea and a 2 degree one.
vec3 waveField(vec3 p, float t) {
    float w1 = sin(p.x * 0.031 + t * 1.2) * cos(p.z * 0.027 + t * 0.9);
    float w2 = sin(p.z * 0.019 - t * 0.7) * cos(p.y * 0.023 + t * 1.1);
    float w3 = sin(p.y * 0.013 + t * 0.5) * cos(p.x * 0.017 - t * 0.8);
    return vec3(w1 + w3 * 0.5, w2 * 0.7, w2 + w1 * 0.5) * 1.157;
}

// The swell has nothing shorter than 203 m, so a camera tens of metres up sees a
// sheet, not a sea. These are ~48 m and ~42 m, and their |vec3| rms is 1.0 too, so
// one gain still means one slope.
vec3 waveChop(vec3 p, float t) {
    float c1 = sin(p.x * 0.13 + t * 2.3) * cos(p.z * 0.11 - t * 1.7);
    float c2 = sin(p.z * 0.15 + t * 1.9) * cos(p.y * 0.12 + t * 2.1);
    return vec3(c1, c2, c1 + c2);
}

// Even the chop stops at 42 m, which at eye level over the bow is still a sheet:
// ~6-9 m ripple, half the chop's slope again, same unit rms.
vec3 waveRipple(vec3 p, float t) {
    float r1 = sin(p.x * 0.9 + t * 4.1) * cos(p.z * 0.7 - t * 3.3);
    float r2 = sin(p.z * 1.1 + t * 3.7) * cos(p.y * 0.8 + t * 4.5);
    return vec3(r1, r2, r1 + r2);
}

// One entry point so the paths cannot disagree. px is metres of surface per pixel,
// length(fwidth(bodyPos0)): a band aliases once a pixel covers half of it. Slope
// halves at each shorter band, so a close camera gets up to 1.15x the dial total.
vec3 waveNormal(vec3 p, float t, float px) {
    return waveField(p, t) * (1.0 - smoothstep(100.0, 300.0, px))
         + waveChop(p, t) * (1.0 - smoothstep(21.0, 60.0, px)) * 0.5
         + waveRipple(p, t) * (1.0 - smoothstep(3.0, 8.0, px)) * 0.25;
}

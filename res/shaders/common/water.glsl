// Sea-wave normals, shared by the two sea paths so they cannot drift apart
// (#1585): oceanShader.fs draws a Mesh body's ocean shell, terrainShader.fs draws
// a Flat sea as painted terrain. Body-space, so the pattern turns with the planet.
//
// Normalized so a caller's multiplier IS the slope it asks for (m of tilt per m of
// sea). Raw, this field's |wn| rms is 0.865, and the two paths multiplied it by
// numbers 20x apart: one "wave 0.8" was a 41 degree sea and a 2 degree one.
//
// No band crosses the body axes and no two bands share a direction: an axis-crossed
// set beats into a rectilinear lattice, which read as a woven grid wherever a pixel
// undersampled it (#1706). Unit dirs cost nothing, so the rms math is unchanged.

vec3 waveField(vec3 p, float t) {
    const vec3 u1 = vec3( 0.940, 0.0, 0.342), v1 = vec3(-0.342, 0.0, 0.940);
    const vec3 u2 = vec3(-0.766, 0.0, 0.643), v2 = vec3(-0.643, 0.0,-0.766);
    const vec3 u3 = vec3( 0.259, 0.966, 0.0), v3 = vec3( 0.0, 0.0, 1.0);
    float w1 = sin(dot(p,u1) * 0.031 + t * 1.2) * cos(dot(p,v1) * 0.027 + t * 0.9);
    float w2 = sin(dot(p,u2) * 0.019 - t * 0.7) * cos(dot(p,v2) * 0.023 + t * 1.1);
    float w3 = sin(dot(p,u3) * 0.013 + t * 0.5) * cos(dot(p,v3) * 0.017 - t * 0.8);
    return vec3(w1 + w3 * 0.5, w2 * 0.7, w2 + w1 * 0.5) * 1.157;
}

// A band is a product of two sinusoids, so its spectrum sits on the DIAGONAL
// wavevector: swell ~153 m, roll ~54 m, chop ~37 m, ripple ~5.5 m. Each gets the
// octave [lambda/4, lambda/2] of metres-of-surface-per-pixel, and nothing above it.
vec3 waveRoll(vec3 p, float t) {
    const vec3 u = vec3( 0.574, 0.0,-0.819), v = vec3( 0.819, 0.0, 0.574);
    float e1 = sin(dot(p,u) * 0.090 + t * 1.6) * cos(dot(p,v) * 0.075 - t * 1.3);
    float e2 = sin(dot(p,v) * 0.100 - t * 1.5) * cos(dot(p,u) * 0.082 + t * 1.4);
    return vec3(e1, e2, e1 + e2);
}

vec3 waveChop(vec3 p, float t) {
    const vec3 u = vec3( 0.342, 0.0, 0.940), v = vec3(-0.940, 0.0, 0.342);
    float c1 = sin(dot(p,u) * 0.13 + t * 2.3) * cos(dot(p,v) * 0.11 - t * 1.7);
    float c2 = sin(dot(p,v) * 0.15 + t * 1.9) * cos(dot(p,u) * 0.12 + t * 2.1);
    return vec3(c1, c2, c1 + c2);
}

vec3 waveRipple(vec3 p, float t) {
    const vec3 u = vec3(-0.423, 0.906, 0.0), v = vec3( 0.0, 0.0, 1.0);
    float r1 = sin(dot(p,u) * 0.9 + t * 4.1) * cos(dot(p,v) * 0.7 - t * 3.3);
    float r2 = sin(dot(p,v) * 1.1 + t * 3.7) * cos(dot(p,u) * 0.8 + t * 4.5);
    return vec3(r1, r2, r1 + r2);
}

// One entry point so the paths cannot disagree. px is metres of surface per pixel:
// fwidth of a mesh position, or solved analytically for the sea quad. A band lives
// only in [lambda/4, lambda/2]: past the half it folds, whatever its amplitude.
vec3 waveNormal(vec3 p, float t, float px) {
    if(px > 76.0) { return vec3(0.0); }   // a pixel spans half the swell
    vec3 n = waveField(p, t) * (1.0 - smoothstep(34.0, 76.0, px));
    float fRoll = 1.0 - smoothstep(12.0, 27.0, px);
    if(fRoll > 0.0) { n += waveRoll(p, t) * (fRoll * 0.35); }
    float fChop = 1.0 - smoothstep(8.0, 18.5, px);
    if(fChop > 0.0) { n += waveChop(p, t) * (fChop * 0.5); }
    float fRipple = 1.0 - smoothstep(1.3, 2.8, px);
    if(fRipple > 0.0) { n += waveRipple(p, t) * (fRipple * 0.25); }
    return n;
}

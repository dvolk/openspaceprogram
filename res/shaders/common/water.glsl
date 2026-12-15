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

// A band is a product of two sinusoids, so its spectrum sits on the DIAGONAL
// wavevector: sqrt(0.031^2+0.027^2) is 153 m, not the 203 m its axis constants
// read as. Shortest swell ~153 m, chop ~34-37 m, ripple ~4.6-5.5 m, |vec3| rms 1.
vec3 waveChop(vec3 p, float t) {
    float c1 = sin(p.x * 0.13 + t * 2.3) * cos(p.z * 0.11 - t * 1.7);
    float c2 = sin(p.z * 0.15 + t * 1.9) * cos(p.y * 0.12 + t * 2.1);
    return vec3(c1, c2, c1 + c2);
}

vec3 waveRipple(vec3 p, float t) {
    float r1 = sin(p.x * 0.9 + t * 4.1) * cos(p.z * 0.7 - t * 3.3);
    float r2 = sin(p.z * 1.1 + t * 3.7) * cos(p.y * 0.8 + t * 4.5);
    return vec3(r1, r2, r1 + r2);
}

// One entry point so the paths cannot disagree. px is metres of surface per pixel,
// length(fwidth(bodyPos0)); each window opens at half that band's diagonal wavelength
// -- the pixel where it would alias -- and closes near 2x. Slope halves per band.
vec3 waveNormal(vec3 p, float t, float px) {
    if(px > 300.0) { return vec3(0.0); }   // orbit: a pixel spans the whole swell
    vec3 n = waveField(p, t) * (1.0 - smoothstep(76.0, 300.0, px));
    float fChop = 1.0 - smoothstep(17.0, 60.0, px);
    if(fChop > 0.0) { n += waveChop(p, t) * (fChop * 0.5); }
    float fRipple = 1.0 - smoothstep(2.3, 8.0, px);
    if(fRipple > 0.0) { n += waveRipple(p, t) * (fRipple * 0.25); }
    return n;
}

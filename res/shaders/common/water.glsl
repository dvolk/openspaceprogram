// Sea-wave normals, shared by the two sea paths so they cannot drift apart
// (#1585): oceanShader.fs draws a Mesh body's ocean shell, terrainShader.fs draws
// a Flat sea as painted terrain. Both perturb their shading normal with this.
// Body-space, so the pattern is fixed to the surface and turns with the planet.
//
// Normalized to unit slope rms, so a caller's multiplier IS the slope it asks for
// (metres of tilt per metre of sea). Raw, this field's |wn| rms is 0.865, and the
// two paths multiplied it by numbers 20x apart: one "wave 0.8" was a 41 degree sea
// and the other a 2 degree one.
vec3 waveField(vec3 p, float t) {
    float w1 = sin(p.x * 0.031 + t * 1.2) * cos(p.z * 0.027 + t * 0.9);
    float w2 = sin(p.z * 0.019 - t * 0.7) * cos(p.y * 0.023 + t * 1.1);
    float w3 = sin(p.y * 0.013 + t * 0.5) * cos(p.x * 0.017 - t * 0.8);
    return vec3(w1 + w3 * 0.5, w2 * 0.7, w2 + w1 * 0.5) * 1.157;
}

// The steepest wave here is ~200 m (2 pi / 0.031): past half of it a pixel averages
// the pattern into moire, so the waves go out. Fade on metres-of-surface-per-pixel
// (px = length(fwidth(bodyPos0))), not distance: at 2 km a pixel is 4 m below it.
float waveFade(float px) {
    return 1.0 - smoothstep(100.0, 300.0, px);
}

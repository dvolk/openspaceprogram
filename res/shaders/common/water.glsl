// Sea-wave normals, shared by the two sea paths so they cannot drift apart
// (#1585): oceanShader.fs draws a Mesh body's ocean shell, terrainShader.fs draws
// a Flat sea as painted terrain. Both perturb their shading normal with this.
// Body-space, so the pattern is fixed to the surface and turns with the planet.
vec3 waveField(vec3 p, float t) {
    float w1 = sin(p.x * 0.031 + t * 1.2) * cos(p.z * 0.027 + t * 0.9);
    float w2 = sin(p.z * 0.019 - t * 0.7) * cos(p.y * 0.023 + t * 1.1);
    float w3 = sin(p.y * 0.013 + t * 0.5) * cos(p.x * 0.017 - t * 0.8);
    return vec3(w1 + w3 * 0.5, w2 * 0.7, w2 + w1 * 0.5);
}

// Past ~50 km a pixel covers a wavelength, so the sines alias into moire and the
// sea goes flat again. The includer passes its own camera distance.
float waveFade(float dist) {
    return 1.0 - smoothstep(20000.0, 80000.0, dist);
}

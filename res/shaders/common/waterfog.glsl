// Underwater absorption and inscatter along camRel -> fragRel through a water
// sphere of radius R. A ray never entering the sphere is untouched. Expects
// daylight.glsl first (skyDay); docs/terrain.md owns the law.
vec3 applyWaterFog(vec3 col, vec3 camRel, vec3 fragRel, float R,
                   vec3 seaColour, vec3 sunDir) {
    if (R <= 0.0) { return col; }
    vec3 d = fragRel - camRel;
    float L = length(d);
    if (!(L > 0.0)) { return col; }
    vec3 n = d / L;
    float b = dot(camRel, n);
    float c = dot(camRel, camRel) - R * R;
    float disc = b * b - c;
    if (disc <= 0.0) { return col; }
    float sq = sqrt(disc);
    float t0 = max(-b - sq, 0.0);
    float t1 = min(-b + sq, L);
    float waterLen = t1 - t0;
    if (waterLen <= 0.0) { return col; }
    // Clear-water absorption: red goes first, then green; blue carries furthest.
    vec3 absorb = vec3(0.12, 0.028, 0.016);
    vec3 trans = exp(-absorb * waterLen);
    float day = skyDay(dot(sunDir, normalize(fragRel)));
    vec3 murk = seaColour * 0.30 * (0.06 + 0.94 * day);
    return col * trans + murk * (1.0 - trans);
}

// Skylight (#1498): the air column lights from the whole dome; airless bodies get
// only ground bounce, and twilight reaches below the horizon by skyParams.y. One
// law for terrain and parts so a hull's shadow side cannot be brighter than the
// ground under it. Expects daylight.glsl first; docs/terrain.md owns the numbers.
vec3 skyAmbient(vec3 N, vec3 up, vec3 sunDir, vec3 hazeColor, vec3 skyParams) {
    float sunAlt = dot(up, sunDir);
    float sky = dot(N, up) * 0.5 + 0.5;
    vec3 bounce = vec3(0.02, 0.018, 0.015) * smoothstep(-0.02, 0.15, sunAlt);
    vec3 skyTint = mix(vec3(1.0), hazeColor, 0.5);
    float twi = smoothstep(-skyParams.y, 0.3, sunAlt);
    /* The dome stays lit to sunAlt -0.25 while this ramp closes at skyParams.y, so
       dusk is a black plane under a bright sky (#1589); the gate is the dome's own
       day window, shutting this off past ~13 deg of sun elevation. */
    float duskGate = domeGlow(sunAlt) * (1.0 - skyDay(sunAlt));
    twi = mix(twi, 1.0, duskGate * skyParams.z);
    return bounce + skyParams.x * twi * skyTint * sky;
}

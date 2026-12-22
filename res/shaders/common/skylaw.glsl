// The air shell's own surface-view sky colour: brighter on the sun side, pale
// toward the horizon. One law for the dome and for what the sea mirrors along
// refl (#1715); docs/terrain.md owns the numbers.
vec3 domeSky(vec3 up, vec3 sunDir, vec3 skyColor, float horizonMix) {
    vec3 c = mix(skyColor, vec3(1.0), 0.30 * (0.5 + 0.5 * dot(sunDir, up)));
    return mix(c, vec3(0.85, 0.90, 1.0), 0.45 * horizonMix);
}

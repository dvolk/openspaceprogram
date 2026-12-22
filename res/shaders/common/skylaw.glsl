// The air shell's own surface-view sky colour: brighter on the sun side, pale
// toward the horizon, warm toward the star. One law for the dome that paints it and
// the sea that mirrors it (#1715, #1707); docs/terrain.md owns the numbers.
// `up` is the zenith of whoever is asking: the dome passes the shell normal at the
// sky point, the sea its wave patch's UN-WAVED zenith (only refl carries the swell).
// glowMix is the dome's cos^2 window toward the star -- the sea feeds it refl, not V.
vec3 domeSky(vec3 up, vec3 sunDir, vec3 skyColor, float horizonMix, float glowMix) {
    vec3 c = mix(skyColor, vec3(1.0), 0.30 * (0.5 + 0.5 * dot(sunDir, up)));
    c = mix(c, vec3(0.85, 0.90, 1.0), 0.45 * horizonMix);
    return c + vec3(1.0, 0.55, 0.30) * (0.55 * glowMix);
}

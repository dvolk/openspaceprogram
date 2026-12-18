// Seamless 3D value noise for body-scale material fields (moisture, rock hue,
// strata warp): sampled on the unit direction, so there is no pole/seam.
float terrHash(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

float terrNoise(vec3 q) {
    vec3 i = floor(q);
    vec3 f = q - i;
    f = f * f * (3.0 - 2.0 * f);
    float a = terrHash(i);
    float b = terrHash(i + vec3(1.0, 0.0, 0.0));
    float c = terrHash(i + vec3(0.0, 1.0, 0.0));
    float d = terrHash(i + vec3(1.0, 1.0, 0.0));
    float e = terrHash(i + vec3(0.0, 0.0, 1.0));
    float g = terrHash(i + vec3(1.0, 0.0, 1.0));
    float h = terrHash(i + vec3(0.0, 1.0, 1.0));
    float n = terrHash(i + vec3(1.0, 1.0, 1.0));
    float x0 = mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
    float x1 = mix(mix(e, g, f.x), mix(h, n, f.x), f.y);
    return mix(x0, x1, f.z);
}

float terrFbm(vec3 q) {
    return terrNoise(q) * 0.62
         + terrNoise(q * 2.13 + vec3(5.2, 1.3, 7.1)) * 0.38;
}

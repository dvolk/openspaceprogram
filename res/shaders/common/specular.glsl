// One GGX sun lobe for every world surface (#1772): terrain ground specular and
// parts share it so a hull's highlight agrees with the ground it stands on.
// Returns reflected sun radiance before sun colour and direct visibility:
// F0 is normal-incidence reflectance (scalar soil/snow, albedo-tinted metal).
vec3 ggxSunLobe(vec3 N, vec3 V, vec3 L, float rough, vec3 F0) {
    float NoL = max(dot(N, L), 0.0);
    float NoV = max(dot(N, V), 1e-3);
    vec3 Hv = normalize(L + V);
    float NoH = max(dot(N, Hv), 0.0);
    float VoH = max(dot(V, Hv), 0.0);
    float r = clamp(rough, 0.06, 1.0);
    float a = r * r;
    float a2 = a * a;
    float dh = NoH * NoH * (a2 - 1.0) + 1.0;
    float D = a2 / (3.14159265 * dh * dh);
    float kg = (r + 1.0) * (r + 1.0) * 0.125;
    float G = (NoL / (NoL * (1.0 - kg) + kg))
            * (NoV / (NoV * (1.0 - kg) + kg));
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VoH, 5.0);
    return clamp((D * G / (4.0 * NoL * NoV + 1e-4)) * F, 0.0, 8.0) * NoL;
}

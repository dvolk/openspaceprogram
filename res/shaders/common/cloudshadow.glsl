// Cloud-deck coverage at the point where a fragment's sun ray leaves the cloud
// shell. 0 = clear, 1 = full cover. Layout/drift match cloudShader.vs and the
// BuildClouds bake (equirect.h); a ray that misses or starts past the shell is clear.
float cloudCoverAlongSun(vec3 bodyPos, vec3 sunB, float cloudRadius,
                         float drift, sampler2D tex) {
    if (cloudRadius <= 0.0) return 0.0;
    float b = dot(bodyPos, sunB);
    float c = dot(bodyPos, bodyPos) - cloudRadius * cloudRadius;
    float disc = b * b - c;
    if (disc <= 0.0) return 0.0;
    float t = -b + sqrt(disc);
    if (t <= 0.0) return 0.0;
    vec3 q = normalize(bodyPos + t * sunB);
    float u = atan(q.z, q.x) * (-0.15915494309);   // -phi / (2 pi)
    float v = acos(clamp(q.y, -1.0, 1.0)) * 0.31830988618;
    return texture(tex, vec2(u + drift, v)).r;
}

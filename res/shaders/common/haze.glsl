// Aerial perspective (#1497): beta falls off exponentially from the datum;
// slant depth at the path's midpoint altitude, night gated like the sky dome.
// Included by terrainShader.fs and oceanShader.fs, which both pull in
// common/daylight.glsl first; docs/terrain.md owns the law.
// Expects camRel, hazeColor and hazeParams -- the includer declares them.
vec3 applyHaze(vec3 col, vec3 fragRel, vec3 sunDir) {
    if(hazeParams.w < 0.5) { return col; }
    float dist = length(fragRel - camRel);
    float zMid = max(0.0, 0.5 * ((length(camRel) - hazeParams.z)
                               + (length(fragRel) - hazeParams.z)));
    float fog = 1.0 - exp(-dist * hazeParams.x * exp(-zMid * hazeParams.y));
    // Gate at the FRAGMENT: from orbit the camera can be sunlit while the
    // limb it sees is night (the dome's orbital branch gates per-point too).
    float day = skyDay(dot(sunDir, normalize(fragRel)));
    vec3 tint = mix(hazeColor, vec3(0.85, 0.90, 1.0), 0.45);  // dome horizon
    return mix(col, tint, fog * day);
}

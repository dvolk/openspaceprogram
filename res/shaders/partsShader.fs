#version 450

in vec3 normal0;
in vec2 uv0;
in vec3 fragRel0;   // body-relative position (render-frame axes)
in vec3 seaRel0;    // fragment relative to the sea point under renderOrigin

out vec4 fragColor;

uniform vec3 lightDirection;   // direction light travels (sun -> object)
// 1 = sunlit, 0 = inside a body's shadow (see ComputeTerrainShadow).
uniform float shadow;

/* Authoring overrides (VAB): alpha < 1 draws a translucent ghost; tint
   multiplies the lit color for selection highlighting; flat = 1 replaces
   the directional light with uniform studio lighting (the editor look).
   Defaults (1.0, white, 0.0) reproduce the plain opaque flight part. */
uniform float alpha;
uniform vec3 tint;
uniform float flatLight;   // "flat" is a reserved GLSL interpolation keyword

/* The environment terrain and ocean already read (#1770): skylight, haze, murk
   and cloud shadows in render-frame axes. Zeroed = the editor/ghost look. */
uniform vec3 camRel;       // camera relative to body centre (small numbers)
uniform vec3 envOrigin;    // renderOrigin - body centre, matches the vertex shader
uniform mat3 bodyRot;      // body-fixed axes -> render-frame axes
uniform vec3 hazeColor;    // atmosphere.color -- the sky dome's tint
uniform vec4 hazeParams;   // beta0 [1/m], 1/H [1/m], sea-level radius [m], on/off
uniform vec3 skyParams;    // x skylight gain, y twilight depth, z dusk gain
uniform vec4 cloudParams;  // x cloud-shell radius [m] (0 = no deck), y drift, z strength
uniform vec3 seaColor;
uniform float waterRadius; // [m] Mesh-sea sphere; 0 = no water volume
uniform float camAlt;      // [m] camera over that datum, from CPU doubles
uniform sampler2D mytexture;
uniform sampler2D cloudTex;

#include "common/daylight.glsl"
#include "common/skylight.glsl"
#include "common/haze.glsl"
#include "common/waterfog.glsl"
#include "common/cloudshadow.glsl"

void main()
{
    vec2 uv1 = uv0;
    uv1.y = 1 - uv1.y; // ??
    vec4 tex_color = texture(mytexture, uv1);
    vec3 N = normalize(normal0);
    vec3 sunDir = normalize(-lightDirection);   // towards the sun
    vec3 up = normalize(fragRel0);              // local vertical at the fragment
    mat3 toBody = transpose(bodyRot);

    float cloudVis = 1.0;
    if (cloudParams.x > 0.0) {
        float cover = cloudCoverAlongSun(toBody * fragRel0,
                                         normalize(toBody * sunDir),
                                         cloudParams.x, cloudParams.y, cloudTex);
        cloudVis = 1.0 - cloudParams.z * cover;
    }

    float direct = max(dot(sunDir, N), 0.0) * shadow * cloudVis;
    vec3 lit = vec3(direct) + skyAmbient(N, up, sunDir, hazeColor, skyParams);
    if (flatLight > 0.0) {
        /* Studio override (VAB/ghost): the old uniform light, floors included. */
        lit = vec3(mix(clamp(dot(sunDir, N), 0.15, 1.0), 1.0, flatLight));
    }
    vec3 color = tex_color.rgb * lit * tint;

    /* Same medium switch as terrainShader.fs: water first, air haze above it.
       The side test is 2 R (s . up) + |s|^2 < 0 in small coordinates s: comparing
       |fragRel0| against a 6.4e6 m float radius quantizes to 0.5 m (#1708). */
    const bool camIn = waterRadius > 0.0 && camAlt < 0.0;
    const bool fragUnder = waterRadius > 0.0
        && dot(seaRel0, normalize(envOrigin)) * 2.0 * waterRadius
           + dot(seaRel0, seaRel0) < 0.0;
    if(camIn || fragUnder) {
        color = applyWaterFog(color, camRel, fragRel0, waterRadius, seaColor, sunDir);
    }
    if(!camIn) {
        color = applyHaze(color, fragRel0, sunDir);
    }

    // Alpha is written from the uniform, NOT from the lit color: scaling the
    // framebuffer alpha by light/shadow leaks the scene's lighting into it
    // (invisible in-game, but the F12 screenshot saved shaded parts as
    // translucent). Opaque parts keep alpha = 1.
    fragColor = vec4(color, alpha);
}

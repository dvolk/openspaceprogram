#version 450

in vec3 normal0;
in vec2 uv0;
in vec3 fragRel0;     // body-relative position (render-frame axes)
in vec3 fragRender0;  // render-frame position, small near the focus
in vec3 seaRel0;      // fragment relative to the sea point under renderOrigin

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
uniform vec3 camRender;    // camera in the render frame (origin = renderOrigin)
uniform vec3 envOrigin;    // renderOrigin - body centre, matches the vertex shader
uniform mat3 bodyRot;      // body-fixed axes -> render-frame axes
uniform vec3 hazeColor;    // atmosphere.color -- the sky dome's tint
uniform vec4 hazeParams;   // beta0 [1/m], 1/H [1/m], sea-level radius [m], on/off
uniform vec3 skyParams;    // x skylight gain, y twilight depth, z dusk gain
uniform vec4 cloudParams;  // x cloud-shell radius [m] (0 = no deck), y drift, z strength
uniform vec3 seaColor;
uniform float waterRadius; // [m] Mesh-sea sphere; 0 = no water volume
uniform float camAlt;      // [m] camera over that datum, from CPU doubles
uniform float atmos;       // 1 where the body has air the sky mirror reflects
/* Finish (#1772): roughness 0 mirror .. 1 matte; metal 0 dielectric .. 1 metal
   (albedo tints F0 and the diffuse term fades). Set per part from parts.json. */
uniform float roughness;
uniform float metal;
uniform sampler2D mytexture;
uniform sampler2D cloudTex;

#include "common/daylight.glsl"
#include "common/skylight.glsl"
#include "common/specular.glsl"
#include "common/haze.glsl"
#include "common/waterfog.glsl"
#include "common/cloudshadow.glsl"
#include "common/skylaw.glsl"

void main()
{
    vec2 uv1 = uv0;
    uv1.y = 1 - uv1.y; // ??
    vec4 tex_color = texture(mytexture, uv1);
    vec3 N = normalize(normal0);
    vec3 sunDir = normalize(-lightDirection);   // towards the sun
    vec3 up = normalize(fragRel0);              // local vertical at the fragment
    mat3 toBody = transpose(bodyRot);

    vec3 color;
    if (flatLight > 0.0) {
        /* Studio override (VAB/ghost): the old uniform light, no world finish. */
        float studio = mix(clamp(dot(sunDir, N), 0.15, 1.0), 1.0, flatLight);
        color = tex_color.rgb * studio;
    } else {
        float cloudVis = 1.0;
        if (cloudParams.x > 0.0) {
            float cover = cloudCoverAlongSun(toBody * fragRel0,
                                             normalize(toBody * sunDir),
                                             cloudParams.x, cloudParams.y, cloudTex);
            cloudVis = 1.0 - cloudParams.z * cover;
        }

        float NoL = max(dot(sunDir, N), 0.0);
        float directVis = shadow * cloudVis;
        vec3 F0 = mix(vec3(0.04), tex_color.rgb, metal);
        /* Softer hull light (#1776): fill x5, direct x0.8, capped so a thick-atmosphere
           body (skyParams.x saturates) cannot blow a white hull out over the terrain. */
        vec3 hullFill = min(skyAmbient(N, up, sunDir, hazeColor, skyParams) * 5.0,
                            vec3(0.6));
        vec3 lit = vec3(NoL * directVis * 0.8) + hullFill;
        color = tex_color.rgb * (1.0 - metal) * lit;

        /* World env present (editor/plume draws pass camRel = 0): add GGX sun
           lobe + Fresnel sky mirror, sharing terrain's and the sea's laws. */
        if (dot(camRel, camRel) > 0.0) {
            float rough = clamp(roughness, 0.06, 1.0);
            vec3 Vview = normalize(camRender - fragRender0);
            float NoV = max(dot(N, Vview), 1e-3);
            color += vec3(1.0, 0.98, 0.94)
                   * ggxSunLobe(N, Vview, sunDir, rough, F0) * directVis;
            vec3 Fenv = F0 + (1.0 - F0) * pow(1.0 - NoV, 5.0);
            vec3 refl = reflect(-Vview, N);
            /* Roughness in squares: the sky mirror is a sharp reflect() with no
               blurred env, so a rough hull needs it gone, not just dimmed. */
            color += skyReflect(refl, up, sunDir, hazeColor, atmos)
                   * Fenv * (1.0 - rough) * (1.0 - rough);
        }
    }
    color *= tint;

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

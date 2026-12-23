#version 450

out vec4 fragColor;

uniform vec3 seaColor;
uniform vec3 lightDirection;   // direction light travels (sun -> planet)
uniform float time;
uniform mat4 Normal;           // body-to-world
uniform vec3 camRel;           // camera relative to body centre (small numbers)
uniform float oceanRadius;     // exact sea-shell radius [m] (#1645)
uniform float camAlt;          // camera altitude above the sea sphere [m]
uniform vec3 camRadial;        // body-space unit: centre -> camera
uniform vec3 camFwd;           // camera basis in body space
uniform vec3 camRight;
uniform vec3 camUp;
uniform vec2 tanHalf;          // tan(fov/2) * (aspect, 1)
uniform vec2 viewport;         // drawing buffer size [px]
uniform float zNear;
uniform vec3 hazeColor;        // atmosphere.color -- the sky dome's tint
uniform vec4 hazeParams;       // beta0 [1/m], 1/H [1/m], sea-level radius [m], on/off
uniform float atmos;           // 1 where the body has air light passes through (#1497)
uniform vec2 seaParams;        // authored surface.sea_glint, surface.sea_waves (#1585)
uniform vec4 cloudParams;      // x cloud-shell radius [m], y drift, z shadow strength
uniform sampler2D cloudTex;

#include "common/daylight.glsl"
#include "common/haze.glsl"
#include "common/water.glsl"
#include "common/waterfog.glsl"
#include "common/cloudshadow.glsl"
#include "common/skylaw.glsl"

void main()
{
    /* This solve IS the sea surface: the draw is a screen quad, so nothing else
       decides where water starts (#1645, #1585). Sub-camera frame + Vieta root +
       forward depth avoid body-scale cancellation. */
    mat3 bodyRot = mat3(Normal);
    vec3 camLocal = transpose(bodyRot) * camRel;
    // Per-sample ray: the depth test runs per MSAA sample but gl_FragDepth is
    // per fragment; a pixel-centre ray let samples on a flat shelf disagree
    // around the coast. Reading gl_SamplePosition requests per-sample shading.
    // The clamp is for --msaa none: one sample per pixel leaves the built-in
    // meaningless, and the ray must stay inside the pixel either way.
    vec2 samplePos = floor(gl_FragCoord.xy) + clamp(gl_SamplePosition.xy, 0.0, 1.0);
    vec2 ndc = samplePos / viewport * 2.0 - 1.0;
    vec3 rayDir = normalize(camFwd + camRight * (ndc.x * tanHalf.x)
                                   + camUp * (ndc.y * tanHalf.y));
    float R = oceanRadius;
    float b = (R + camAlt) * dot(camRadial, rayDir);
    float c = camAlt * (2.0 * R + camAlt);
    float disc = b * b - c;
    if (disc < 0.0) discard;
    float sq = sqrt(disc);
    float tHit;
    if (camAlt > 0.0) {
        float tFar = -b + sq;
        if (tFar <= 0.0) discard;
        tHit = c / tFar;
    } else {
        /* Inside, -b + sq subtracts two ~4.5e6 floats: 0.3 m of noise on a 4 m
           answer, and a flipped sign within ~0.15 m of the surface. The divided
           form costs one op and stays exact (#1494). */
        tHit = b >= 0.0 ? -c / (b + sq) : -b + sq;
    }
    if (tHit <= 0.0) discard;
    float fwd = tHit * dot(rayDir, camFwd);
    if (fwd <= 0.0) discard;
    // Reverse-Z: 1 is the near wall. A hit inside zNear would read past it; the
    // clamp parks those fragments there instead of off the range's end.
    gl_FragDepth = clamp(zNear / fwd, 0.0, 1.0);
    vec3 pHit = camLocal + tHit * rayDir;

    vec3 N = normalize(bodyRot * normalize(pHit));
    // camera -> surface, built from two body-local vectors: hitWorld - cameraPos
    // subtracts two ~6.4e6 floats, which quantizes the direction in ~0.5 m blocks
    // and stepped every angle this shader reads off V.
    vec3 V = bodyRot * normalize(pHit - camLocal);
    vec3 sunDir = -lightDirection;               // towards the sun

    float cloudVis = 1.0;
    if (cloudParams.x > 0.0) {
        vec3 sunB = normalize(transpose(bodyRot) * sunDir);
        float cover = cloudCoverAlongSun(pHit, sunB, cloudParams.x,
                                         cloudParams.y, cloudTex);
        cloudVis = 1.0 - cloudParams.z * cover;
    }

    // Wave normals (common/water.glsl, shared with the flat-sea path #1585). The
    // field is unit rms and SWELL_SLOPE is the slope both sea paths apply, so the
    // body's sea_waves=1 asks for that same swell either way. The glint lobe stays
    // per path.
    float px = tHit * (2.0 * tanHalf.x / viewport.x) / max(abs(dot(rayDir, N)), 1e-4);
    // pHit comes from gl_FragCoord, so fwidth(pHit) is only defined per 2x2 quad:
    // its wave fade banded, and from below that read as a stair-stepped window.
    vec3 surfUp = N;
    vec3 wn = bodyRot * waveNormal(pHit, time, px);
    wn -= dot(wn, N) * N;
    N = normalize(N + wn * (SWELL_SLOPE * seaParams.y));

    // Fresnel: the sea mirrors more at glancing angles, so the horizon is a
    // mirror and the water under your feet isn't.
    float cosTheta = clamp(dot(N, -V), 0.0, 1.0);

    /* Glint: tight while the pixel resolves the swell (the tilted normals ARE the
       scatter there), widening from swellPx -- where the field itself ends, so no
       band of sea is ever flat AND glinting -- to the unresolved spread from altitude. */
    const float lobeTight = 512.0;        // exponent while the swell resolves
    const float lobeWide = 24.0;          // ...once the pixel smears it
    const float unresPx = 300.0;          // px past swellPx: fully smeared
    const float widePeak = 26.0 / 514.0;  // wide lobe's peak vs the tight one
    vec3 H = normalize(sunDir - V);
    float unres = clamp((px - swellPx) / unresPx, 0.0, 1.0);
    float lobe = mix(lobeTight, lobeWide, unres);
    float spec = pow(max(dot(N, H), 0.0), lobe) * (3.0 * seaParams.x)
               * mix(1.0, widePeak, unres);

    /* What the sea mirrors: the dome's own sky law (skylaw.glsl) along refl. The
       horizon ramp and the star's glow follow the waved normal; the sun-side ramp
       reads the patch's un-waved zenith. It rides `atmos`, not the haze switch. */
    float dayUp = skyDay(dot(sunDir, surfUp));
    vec3 refl = reflect(V, N);
    float reflUp = clamp(dot(refl, surfUp), 0.0, 1.0);
    /* The dome is brightest at its horizon, and brightest of all there toward the
       star; a mirror missing that paints a dark cliff along the waterline from a low
       vantage, worst on the sunward half (#1715). The pow 12 term is the star's disc. */
    float rs = max(dot(refl, sunDir), 0.0);
    float glowRef = rs * rs;
    /* The dome paints its glow only where it still has alpha, and that falls with
       the day ramp. Mirror the same gate or a night sea glows toward a star that is
       under its own horizon, with no sky above it to mirror (#1715 follow-up). */
    float skyLit = max(dayUp, 0.35 * glowRef * domeGlow(dot(sunDir, surfUp)));
    vec3 skyMirror = atmos
                   * (domeSky(surfUp, sunDir, hazeColor, 1.0 - reflUp,
                              glowRef * skyLit)
                   * (0.10 + 0.90 * dayUp)
                   + vec3(1.0, 0.96, 0.88) * (0.25 * pow(rs, 12.0) * dayUp));
    float F = 0.02 + 0.98 * pow(1.0 - cosTheta, 5.0);   // Schlick: water's F0 is 2%

    /* Depth stand-in, not depth: nothing in this pass knows the water column, so the
       view angle proxies it -- straight down reads deep, grazing reads shallow. #1717
       wants the real number, which would replace these two lines. */
    vec3 deepColor = seaColor * 0.25;
    vec3 waterColor = mix(seaColor, deepColor, cosTheta);

    // Sun lighting + a dim ambient so the night side isn't pure black.
    float diff = max(dot(N, sunDir), 0.0);
    vec3 color = waterColor * (0.06 + diff * 0.94 * cloudVis)
               + vec3(1.0, 0.97, 0.92) * (spec * cloudVis)
               + skyMirror * (F * cloudVis);

    /* Under the surface (camAlt < 0) the outside shading is the wrong law: the
       ceiling is the sky seen through the water, inside Snell's window only, and
       a mirror of the sea outside it. N carries the waves, so the ring shimmers. */
    if (camAlt < 0.0) {
        vec3 hitUp = normalize(bodyRot * pHit);
        float day = skyDay(dot(sunDir, hitUp));
        /* Snell's window looks UP, at the zenith's sky -- not the horizon-pale law
           the dome and the above-water mirror share. #1494 still owes it a sun disc. */
        vec3 sky = atmos * mix(hazeColor, vec3(1.0), 0.35) * (0.10 + 0.90 * day);
        float window = smoothstep(0.62, 0.70, dot(N, V));
        color = mix(seaColor * 0.12, sky, window) * cloudVis;
    }

    /* Air haze above the datum; below it the water is the medium, so the
       camera->surface segment absorbs red first and scatters murk back. */
    if (camAlt >= 0.0) {
        color = applyHaze(color, bodyRot * pHit, sunDir);
    } else {
        color = applyWaterFog(color, camRel, bodyRot * pHit, oceanRadius,
                              seaColor, sunDir);
    }
    /* The alpha stays a literal 1.0: this pass has no water-column term, so any alpha
       below 1 is a window onto whatever an earlier pass left in the pixel -- seabed
       murk read as a coastline, and raw space past the floor (#1716). */
    fragColor = vec4(color, 1.0);
}

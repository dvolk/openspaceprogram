#version 450

in vec3 worldPos0;
in vec3 worldNormal0;
in vec3 bodyPos0;

out vec4 fragColor;

uniform mat4 MVP;
uniform vec3 cameraPos;
uniform vec3 seaColor;
uniform vec3 lightDirection;   // direction light travels (sun -> planet)
uniform float time;
uniform mat4 Normal;           // body-to-world (shared with VS)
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
uniform vec2 seaParams;        // authored surface.sea_glint, surface.sea_waves (#1585)
uniform vec4 cloudParams;      // x cloud-shell radius [m], y drift, z shadow strength
uniform sampler2D cloudTex;

#include "common/daylight.glsl"
#include "common/haze.glsl"
#include "common/water.glsl"
#include "common/cloudshadow.glsl"

void main()
{
    // Exact sea sphere per fragment (#1645): the 128-grid chord sags ~45 m, so
    // intersect the view ray with the true sphere and write that depth.
    // Sub-camera frame + Vieta root + forward depth avoid body-scale cancellation.
    mat3 bodyRot = mat3(Normal);
    vec3 camLocal = transpose(bodyRot) * camRel;
    // Per-sample ray: the depth test runs per MSAA sample but gl_FragDepth is
    // per fragment; a pixel-centre ray let samples on a flat shelf disagree
    // around the coast. Reading gl_SamplePosition requests per-sample shading.
    vec2 samplePos = floor(gl_FragCoord.xy) + gl_SamplePosition.xy;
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
        tHit = -b + sq;   // inside: the exit hit is the visible surface
    }
    if (tHit <= 0.0) discard;
    float fwd = tHit * dot(rayDir, camFwd);
    if (fwd <= 0.0) discard;
    gl_FragDepth = zNear / fwd;
    vec3 pHit = camLocal + tHit * rayDir;

    vec3 N = normalize(bodyRot * normalize(pHit));
    vec3 hitWorld = (Normal * vec4(pHit, 1.0)).xyz;
    vec3 V = normalize(hitWorld - cameraPos);    // camera -> surface
    vec3 sunDir = -lightDirection;               // towards the sun

    float cloudVis = 1.0;
    if (cloudParams.x > 0.0) {
        vec3 sunB = normalize(transpose(bodyRot) * sunDir);
        float cover = cloudCoverAlongSun(pHit, sunB, cloudParams.x,
                                         cloudParams.y, cloudTex);
        cloudVis = 1.0 - cloudParams.z * cover;
    }

    // Wave normals (common/water.glsl, shared with the flat-sea path #1585). The
    // field is unit rms, so 0.035 is this path's authored swell slope and the body's
    // sea_waves=1 asks for that same swell either way. The glint lobe stays per path.
    vec3 wn = bodyRot * waveNormal(pHit, time, length(fwidth(bodyPos0)));
    wn -= dot(wn, N) * N;
    N = normalize(N + wn * (0.035 * seaParams.y));

    // Fresnel: water reflects more at glancing angles (horizon) and is
    // more transparent looking straight down.
    float cosTheta = clamp(dot(N, -V), 0.0, 1.0);
    float fresnel = pow(1.0 - cosTheta, 4.0);

    // Specular sun highlight (Blinn-Phong, tight lobe for a sharp glint). 3.0 is
    // this path's authored peak, so sea_glint=1 is the look the shell was tuned to.
    vec3 H = normalize(sunDir - V);
    float spec = pow(max(dot(N, H), 0.0), 512.0) * (3.0 * seaParams.x);

    // Depth approximation: looking straight down = more water between
    // camera and sea floor = darker.  Glancing = shallow = lighter.
    vec3 deepColor = seaColor * 0.25;
    vec3 waterColor = mix(seaColor, deepColor, cosTheta);

    // Sun lighting + a dim ambient so the night side isn't pure black.
    float diff = max(dot(N, sunDir), 0.0);
    vec3 color = waterColor * (0.06 + diff * 0.94 * cloudVis)
               + vec3(1.0, 0.97, 0.92) * (spec * cloudVis);

    // Alpha: mostly opaque (you barely see the sea floor from orbit),
    // fully reflective at the horizon.
    float alpha = mix(0.82, 0.98, fresnel);

    color = applyHaze(color, bodyRot * pHit, sunDir);
    fragColor = vec4(color, alpha);
}

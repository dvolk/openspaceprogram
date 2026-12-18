#version 450

in vec3 worldPos0;
in vec3 worldNormal0;
in vec3 bodyPos0;

out vec4 fragColor;

uniform vec3 cameraPos;
uniform vec3 seaColor;
uniform vec3 lightDirection;   // direction light travels (sun -> planet)
uniform float time;
uniform mat4 Normal;           // body-to-world (shared with VS)
uniform vec3 camRel;           // camera relative to body centre (small numbers)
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
    vec3 N = normalize(worldNormal0);
    vec3 V = normalize(worldPos0 - cameraPos);   // camera -> surface
    vec3 sunDir = -lightDirection;               // towards the sun

    float cloudVis = 1.0;
    if (cloudParams.x > 0.0) {
        vec3 sunB = normalize(transpose(mat3(Normal)) * sunDir);
        float cover = cloudCoverAlongSun(bodyPos0, sunB, cloudParams.x,
                                         cloudParams.y, cloudTex);
        cloudVis = 1.0 - cloudParams.z * cover;
    }

    // Wave normals (common/water.glsl, shared with the flat-sea path #1585). The
    // field is unit rms, so 0.035 is this path's authored swell slope and the body's
    // sea_waves=1 asks for that same swell either way. The glint lobe stays per path.
    vec3 wn = mat3(Normal) * waveNormal(bodyPos0, time, length(fwidth(bodyPos0)));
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

    color = applyHaze(color, mat3(Normal) * bodyPos0, sunDir);
    fragColor = vec4(color, alpha);
}

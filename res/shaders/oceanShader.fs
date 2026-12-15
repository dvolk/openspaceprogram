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

#include "common/haze.glsl"
#include "common/water.glsl"

void main()
{
    vec3 N = normalize(worldNormal0);
    vec3 V = normalize(worldPos0 - cameraPos);   // camera -> surface
    vec3 sunDir = -lightDirection;               // towards the sun

    // Wave normals (common/water.glsl, shared with the flat-sea path #1585).
    // 0.035 slope rms is the look this path was tuned to; the shared field is now
    // unit rms, so the flat-sea dial and this constant mean the same thing.
    vec3 wn = mat3(Normal) * waveField(bodyPos0, time);
    wn -= dot(wn, N) * N;
    N = normalize(N + wn * (0.035 * waveFade(length(fwidth(bodyPos0)))));

    // Fresnel: water reflects more at glancing angles (horizon) and is
    // more transparent looking straight down.
    float cosTheta = clamp(dot(N, -V), 0.0, 1.0);
    float fresnel = pow(1.0 - cosTheta, 4.0);

    // Specular sun highlight (Blinn-Phong, tight lobe for a sharp glint).
    vec3 H = normalize(sunDir - V);
    float spec = pow(max(dot(N, H), 0.0), 512.0) * 3.0;

    // Depth approximation: looking straight down = more water between
    // camera and sea floor = darker.  Glancing = shallow = lighter.
    vec3 deepColor = seaColor * 0.25;
    vec3 waterColor = mix(seaColor, deepColor, cosTheta);

    // Sun lighting + a dim ambient so the night side isn't pure black.
    float diff = max(dot(N, sunDir), 0.0);
    vec3 color = waterColor * (0.06 + diff * 0.94)
               + vec3(1.0, 0.97, 0.92) * spec;

    // Alpha: mostly opaque (you barely see the sea floor from orbit),
    // fully reflective at the horizon.
    float alpha = mix(0.82, 0.98, fresnel);

    color = applyHaze(color, mat3(Normal) * bodyPos0, sunDir);
    fragColor = vec4(color, alpha);
}

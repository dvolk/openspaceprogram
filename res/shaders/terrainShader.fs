#version 450

in vec3 normal0;
in vec4 color0;
in vec3 up0;
in vec3 bodyPos0;
in vec3 bodyNormal0;

out vec4 fragColor;

uniform sampler2D detailTex;
uniform mat4 Normal;   // body-to-world (shared with vertex shader)
uniform vec3 lightDirection;
uniform vec3 camRel;       // camera relative to body centre (small numbers)
uniform vec3 hazeColor;    // atmosphere.color -- the sky dome's tint
uniform vec4 hazeParams;   // beta0 [1/m], 1/H [1/m], sea-level radius [m], on/off
uniform vec2 skyParams;    // skylight gain, twilight depth below horizon (dot units)
uniform float detailMix;   // --terrain-texture: scales both carriers at once; 0 takes
                           // the ground texture out of the frame, so a pair can price
                           // how much of the ground read is texture rather than shape
uniform vec4 waterParams;  // --terrain-water: x sea-level radius [m], y glint gain,
                           // z wave strength, w on/off. A Flat sea is terrain painted
                           // one colour, while only Mesh bodies reach oceanShader.fs
                           // (#1585); these carry that look onto the path Earth uses.
uniform float waterTime;

#include "common/haze.glsl"

// Triplanar projection: sample the detail texture on the three
// body-space planes, blend by the normal's dominant axis. The texture
// tiles seamlessly (torus-wrapped noise), so REPEAT wrap is clean.
//
// Two scales, sampled and multiplied in main(): the landed layer
// (512 m tile -> ~4-256 m mottling, the ground read) and the flying
// layer (65536 m tile -> ~512 m-32 km, regional tonal patches). Both
// are darkening-only (the map is centred on 255), so their product
// still only darkens -- it can never re-colour sea or gas-giant bands.
const float texScaleLanded = 1.0 / 512.0;
const float texScaleFlying = 1.0 / 65536.0;

float triplanar(vec3 pos, vec3 norm, float scale) {
    vec3 blend = abs(norm);
    blend = max(blend - 0.2, 0.0);
    blend /= (blend.x + blend.y + blend.z + 0.00001);

    float x = texture(detailTex, pos.yz * scale).r;
    float y = texture(detailTex, pos.xz * scale).r;
    float z = texture(detailTex, pos.xy * scale).r;

    return x * blend.x + y * blend.y + z * blend.z;
}

// Body-space height gradient from the dominant projection only (2 extra
// texture samples). Adjacent terrain fragments almost always share the
// same dominant axis, so the branch is warp-coherent. Driven by the
// LANDED scale only: at the flying scale the eps step is sub-texel and
// the finite difference would read as noise.
vec3 detailGradient(vec3 pos, vec3 norm, float scale) {
    vec3 blend = abs(norm);
    const float eps = 0.5;
    vec3 grad = vec3(0.0);

    if (blend.x >= blend.y && blend.x >= blend.z) {
        float h0 = texture(detailTex, pos.yz * scale).r;
        float hy = texture(detailTex, (pos.yz + vec2(eps, 0)) * scale).r;
        float hz = texture(detailTex, (pos.yz + vec2(0, eps)) * scale).r;
        grad = vec3(0, hy - h0, hz - h0) / eps;
    } else if (blend.y >= blend.z) {
        float h0 = texture(detailTex, pos.xz * scale).r;
        float hx = texture(detailTex, (pos.xz + vec2(eps, 0)) * scale).r;
        float hz = texture(detailTex, (pos.xz + vec2(0, eps)) * scale).r;
        grad = vec3(hx - h0, 0, hz - h0) / eps;
    } else {
        float h0 = texture(detailTex, pos.xy * scale).r;
        float hx = texture(detailTex, (pos.xy + vec2(eps, 0)) * scale).r;
        float hy = texture(detailTex, (pos.xy + vec2(0, eps)) * scale).r;
        grad = vec3(hx - h0, hy - h0, 0) / eps;
    }
    return grad;
}

/* A Flat sea is terrain geometry sitting EXACTLY at seaLevelRadius, so a radius
   test is the water mask -- no extra vertex attribute. On Earth only 0.004% of the
   planet's land lies within 2 m of the datum, so the false band is negligible. */
float waterMask() {
    if(waterParams.w < 0.5) { return 0.0; }
    return abs(length(up0) - waterParams.x) < 2.0 ? 1.0 : 0.0;
}

/* Wave normals as oceanShader.fs builds them: three sine pairs fixed to the body,
   faded past 20-80 km where the frequencies alias into moire at altitude. */
vec3 waveNormal(vec3 p, vec3 N) {
    float w1 = sin(p.x * 0.031 + waterTime * 1.2) * cos(p.z * 0.027 + waterTime * 0.9);
    float w2 = sin(p.z * 0.019 - waterTime * 0.7) * cos(p.y * 0.023 + waterTime * 1.1);
    float w3 = sin(p.y * 0.013 + waterTime * 0.5) * cos(p.x * 0.017 - waterTime * 0.8);
    vec3 wn = mat3(Normal) * vec3(w1 + w3 * 0.5, w2 * 0.7, w2 + w1 * 0.5);
    wn -= dot(wn, N) * N;
    return wn;
}

void main()
{
    vec3 N = normalize(normal0);
    vec3 up = normalize(up0);
    vec3 bNorm = normalize(bodyNormal0);

    // Detail normal: perturb the shading normal with the height gradient
    // so micro-relief catches light. Gradient is body-space; rotate to
    // world via mat3(Normal), project onto the tangent plane, subtract.
    vec3 grad = mat3(Normal) * detailGradient(bodyPos0, bNorm, texScaleLanded);
    grad -= dot(grad, N) * N;
    vec3 Nd = normalize(N - grad * (0.15 * detailMix));

    // Water rides the rest of the lighting, so its waves perturb the shading
    // normal here rather than only the glint below.
    float water = waterMask();
    if(water > 0.0 && waterParams.z > 0.0) {
        float wf = 1.0 - smoothstep(20000.0, 80000.0, length(up0 - camRel));
        Nd = normalize(Nd + waveNormal(bodyPos0, N) * (waterParams.z * wf));
    }

    float NdotL = dot(-lightDirection, Nd);
    float diffuse = max(NdotL, 0.0);

    // Skylight (#1498): the air column lights the ground from the whole dome;
    // airless bodies get only ground bounce, and twilight reaches below the
    // horizon by skyParams.y. docs/terrain.md owns the law.
    float sky = dot(Nd, up) * 0.5 + 0.5;
    float sunAlt = dot(up, -lightDirection);
    vec3 bounce = vec3(0.02, 0.018, 0.015) * smoothstep(-0.02, 0.15, sunAlt);
    vec3 skyTint = mix(vec3(1.0), hazeColor, 0.5);
    float twi = smoothstep(-skyParams.y, 0.3, sunAlt);
    vec3 ambient = mix(bounce, skyParams.x * twi * skyTint + bounce, sky);

    // Detail texture: darken-only modulation of the baked vertex colour.
    // Two scales multiplied (see texScaleLanded/Flying). The map sits at 181+-23 on
    // 255 (measured), so the product lands 0.28..0.85 and mix() darkens the baked
    // colour by 6..29% -- it never re-colours sea or gas-giant bands.
    float detail = triplanar(bodyPos0, bNorm, texScaleLanded)
                 * triplanar(bodyPos0, bNorm, texScaleFlying);
    vec3 albedo = color0.rgb * mix(1.0, detail, 0.4 * detailMix);

    // Sun glint: the mirror lobe the flat-sea path never had. Tight, and it rides
    // the wave normals -- with WAVE at 0 it mirrors the whole sun as one blaze.
    vec3 glint = vec3(0.0);
    if(water > 0.0 && waterParams.y > 0.0) {
        vec3 V = normalize(up0 - camRel);       // camera -> fragment, body-centred
        vec3 sunDir = -lightDirection;          // towards the sun
        vec3 Hs = normalize(sunDir - V);
        glint = vec3(1.0, 0.97, 0.92)
              * (pow(max(dot(Nd, Hs), 0.0), 256.0) * waterParams.y);
    }

    fragColor = vec4(applyHaze(albedo * (diffuse + ambient) + glint, up0,
                              -lightDirection), 1.0);
}

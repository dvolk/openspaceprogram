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
uniform vec3 skyParams;    // x skylight gain, y twilight depth below horizon (dot
                           // units), z the share of the dome's dusk glow the ground
                           // also catches (#1589)
uniform float detailMix;   // --terrain-texture: scales both carriers at once; 0 takes
                           // the ground texture out of the frame, so a pair can price
                           // how much of the ground read is texture rather than shape
uniform vec4 waterParams;  // surface.sea_glint / sea_waves, --terrain-water overriding:
                           // x sea-level radius [m], y glint gain, z wave slope, w on.
                           // A Flat sea is terrain painted one colour; only Mesh bodies
                           // reach oceanShader.fs, so this is how Earth's sea shimmers.
uniform float waterTime;

#include "common/haze.glsl"
#include "common/water.glsl"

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
   test is the water mask -- no extra vertex attribute. Cost, measured by
   --terrain-transect: 0.083% of the planet is land within 2 m of the datum, a ~2 km
   band along every coast, and it gets waves on it. */
float waterMask() {
    if(waterParams.w < 0.5) { return 0.0; }
    return abs(length(up0) - waterParams.x) < 2.0 ? 1.0 : 0.0;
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
        // WAVE is a slope now, and 1.0 is the shell's authored 0.035 m/m: one unit
        // for both sea paths, which is the point of sharing the field. It rode the
        // raw field -- 20x this -- which read as the sea going dark, not wavy.
        vec3 wn = mat3(Normal) * waveNormal(bodyPos0, waterTime,
                                            length(fwidth(bodyPos0)));
        wn -= dot(wn, N) * N;
        Nd = normalize(Nd + wn * (waterParams.z * 0.035));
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
    /* The dome stays lit to sunAlt -0.25 while this ramp closes at skyParams.y, so
       dusk is a black plane under a bright sky (#1589). The gate is the dome's own
       day window, which is also what shuts this off past ~13 deg of sun elevation. */
    float duskGate = clamp(sunAlt * 2.0 + 0.5, 0.0, 1.0)
                   * (1.0 - smoothstep(-0.08, 0.22, sunAlt));
    twi = mix(twi, 1.0, duskGate * skyParams.z);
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

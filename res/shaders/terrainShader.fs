#version 450

in vec3 normal0;
in vec4 color0;
in vec3 up0;
in vec3 bodyPos0;
in vec3 bodyNormal0;
in vec4 aux0;   // (palette key tt, full height ASL, concavity, sea shelf factor)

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

/* Per-pixel colour law (src/terragen.h owns the C++ twin for probes). Ramps are
   (t, r, g, b); 16 == kMaxPaletteStops. */
uniform vec4 palette[16];
uniform vec4 paletteLat[16];
uniform int paletteCount;
uniform int paletteLatCount;
uniform vec4 colourParams;   // max_height, sea_level_radius, colour_wash, palette_lat_w
uniform vec4 colourParams2;  // palette_lat_alt, palette_lat_alt_polar, palette_lat_floor, biome_high_m
uniform vec4 colourParams3;  // band_count, bands, flat_sea, unused
uniform vec3 seaColour;

#include "common/daylight.glsl"
#include "common/haze.glsl"
#include "common/water.glsl"

vec3 paletteAtH(float t) {
    if (paletteCount <= 0) return vec3(1.0);
    if (t <= palette[0].x) return palette[0].yzw;
    if (t >= palette[paletteCount - 1].x) return palette[paletteCount - 1].yzw;
    for (int i = 1; i < paletteCount; i++) {
        if (t <= palette[i].x) {
            float f = (t - palette[i - 1].x) / (palette[i].x - palette[i - 1].x);
            return mix(palette[i - 1].yzw, palette[i].yzw, f);
        }
    }
    return vec3(1.0);
}

vec3 paletteAtLat(float t) {
    if (paletteLatCount <= 0) return vec3(1.0);
    if (t <= paletteLat[0].x) return paletteLat[0].yzw;
    if (t >= paletteLat[paletteLatCount - 1].x) return paletteLat[paletteLatCount - 1].yzw;
    for (int i = 1; i < paletteLatCount; i++) {
        if (t <= paletteLat[i].x) {
            float f = (t - paletteLat[i - 1].x)
                    / (paletteLat[i].x - paletteLat[i - 1].x);
            return mix(paletteLat[i - 1].yzw, paletteLat[i].yzw, f);
        }
    }
    return vec3(1.0);
}

vec3 colourWash(vec3 c, float W) {
    float brightness = (c.r + c.g + c.b) / 6.0;
    return (1.0 - W) * c + (2.0 * W) * vec3(brightness);
}

bool climatePolar(float latk) {
    vec3 c = paletteAtLat(clamp(latk, 0.0, 1.0));
    return c.r > 0.55 && c.g > 0.55 && abs(c.r - c.g) < 0.08
        && abs(c.g - c.b) < 0.08;
}

float paletteLatFloor(float latk) {
    if (colourParams2.z >= 0.0) return colourParams2.z;
    if (climatePolar(latk)) return colourParams.x;
    return colourParams2.w;
}

float paletteLatWeight(float latk, float asl) {
    if (paletteLatCount <= 0 || colourParams.w <= 0.0) return 0.0;
    float latAlt = colourParams2.x;
    if (latAlt <= 0.0) return colourParams.w;
    float k2 = latk * latk;
    float rise = colourParams2.y > 0.0
               ? latAlt + (colourParams2.y - latAlt) * k2 * k2
               : latAlt;
    float top = max(rise, paletteLatFloor(latk));
    return colourParams.w * (1.0 - clamp(asl / top, 0.0, 1.0));
}

// Triplanar projection: sample the detail map on the three body-space planes and
// blend by the normal's dominant axis; the torus-wrapped map tiles seamlessly.
// One 512 m landed tile. The old 65536 m flying layer turned the map's value-noise
// lattice into visible 128 m dots from altitude, so it is gone.
const float texScaleLanded = 1.0 / 512.0;

vec3 triplanar(vec3 pos, vec3 norm, float scale) {
    vec3 blend = abs(norm);
    blend = max(blend - 0.2, 0.0);
    blend /= (blend.x + blend.y + blend.z + 0.00001);

    vec3 x = texture(detailTex, pos.yz * scale).rgb;
    vec3 y = texture(detailTex, pos.xz * scale).rgb;
    vec3 z = texture(detailTex, pos.xy * scale).rgb;

    return x * blend.x + y * blend.y + z * blend.z;
}

// Body-space height gradient from the dominant projection only (2 extra
// texture samples). Adjacent terrain fragments almost always share the
// same dominant axis, so the branch is warp-coherent.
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
    float slope = clamp(1.0 - dot(N, up), 0.0, 1.0);

    // Per-pixel colour law: the C++ terrainSurfaceColorH twin, evaluated from the
    // interpolated palette key (aux0), body direction, slope and concavity.
    vec3 pdir = normalize(bodyPos0);
    bool bands = colourParams3.y > 0.5;
    vec3 base;
    if (bands) {
        float y = clamp(pdir.y, -1.0, 1.0);
        float u = 0.5 + 0.5 * y;
        float x = u * colourParams3.x;
        float v = 1.0 - abs(2.0 * (x - floor(x)) - 1.0);
        base = colourWash(paletteAtH(v), colourParams.z);
    } else if (paletteCount > 0) {
        base = colourWash(paletteAtH(aux0.x), colourParams.z);
        if (paletteLatCount > 0 && colourParams.w > 0.0) {
            float latk = clamp(abs(pdir.y), 0.0, 1.0);
            float w = paletteLatWeight(latk, aux0.y);
            if (w > 0.0) {
                base = mix(base, paletteAtLat(latk), w);
            }
        }
        if (colourParams3.z > 0.5 && aux0.y <= 0.0) {
            base = seaColour * aux0.w;
        }
    } else {
        base = color0.rgb;   // fallback default colour_func already baked
    }

    // Slope/curvature material, the shader twin of terrainMaterialColor().
    vec3 albedo;
    if (bands || paletteCount > 0) {
        float lumaB = dot(base, vec3(0.299, 0.587, 0.114));
        vec3 rockCol = mix(base, vec3(lumaB), 0.62) * 0.80
                     + vec3(0.035, 0.030, 0.025);
        float rockW = smoothstep(0.12, 0.42, slope);
        float ao = 1.0 - 0.40 * clamp(aux0.z * 1.2, 0.0, 1.0);
        albedo = clamp(mix(base, rockCol, rockW) * ao, vec3(0.0), vec3(1.0));
    } else {
        albedo = base;
    }

    vec3 dl = triplanar(bodyPos0, bNorm, texScaleLanded);
    // G noise breaks the rock detail threshold edge.
    float rock = smoothstep(0.12, 0.42, slope + (dl.g - 0.5) * 0.10);

    // Detail normal: the R height gradient, stronger on rock faces.
    vec3 grad = mat3(Normal) * detailGradient(bodyPos0, bNorm, texScaleLanded);
    grad -= dot(grad, N) * N;
    vec3 Nd = normalize(N - grad * ((0.15 + 0.30 * rock) * detailMix));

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
    float duskGate = domeGlow(sunAlt) * (1.0 - skyDay(sunAlt));
    twi = mix(twi, 1.0, duskGate * skyParams.z);
    vec3 ambient = mix(bounce, skyParams.x * twi * skyTint + bounce, sky);

    // Detail map: R mottle/grain (darken-only, two scales), G soil clumps, B rock
    // grain. Snow/ice (bright, neutral base) skips soil variation.
    vec3 flatAlbedo = albedo;
    albedo *= mix(1.0, dl.r, 0.4 * detailMix);
    float luma = dot(flatAlbedo, vec3(0.299, 0.587, 0.114));
    float mx = max(flatAlbedo.r, max(flatAlbedo.g, flatAlbedo.b));
    float mn = min(flatAlbedo.r, min(flatAlbedo.g, flatAlbedo.b));
    float snowish = smoothstep(0.55, 0.82, luma)
                  * (1.0 - clamp((mx - mn) * 3.0, 0.0, 1.0));
    float soilGain = 0.55 * detailMix * (1.0 - rock) * (1.0 - 0.75 * snowish);
    albedo *= mix(1.0, 0.78 + 0.44 * dl.g, soilGain);
    float rockGain = 0.85 * detailMix * rock;
    albedo *= mix(1.0, 0.62 + 0.76 * dl.b, rockGain);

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

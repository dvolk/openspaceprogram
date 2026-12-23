#version 450

in vec3 normal0;
in vec4 color0;
in vec3 up0;
in vec3 bodyPos0;
in vec3 bodyNormal0;
in vec4 aux0;      // (palette key tt, full height ASL, concavity, sea shelf factor)

out vec4 fragColor;

uniform sampler2D detailTex;
uniform sampler2D cloudTex;
uniform vec4 cloudParams;  // x cloud-shell radius [m] (0 = no deck), y drift, z shadow strength
uniform sampler2D shadowTex;
uniform mat4 shadowVP;     // body-frame -> sun-shadow clip
uniform vec4 shadowParams; // x enabled, y depth bias, z texel uv, w unused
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
uniform float seaMask;    // >0.5: the land-veto pass -- mark stencil, shade nothing
uniform float waterTime;

/* Per-pixel colour law (src/terragen.h owns the C++ twin for probes). Ramps are
   (t, r, g, b); 16 == kMaxPaletteStops. */
uniform vec4 palette[16];
uniform vec4 paletteLat[16];
uniform int paletteCount;
uniform int paletteLatCount;
uniform vec4 colourParams;   // max_height, sea_level_radius, colour_wash, palette_lat_w
uniform vec4 colourParams2;  // palette_lat_alt, palette_lat_alt_polar, palette_lat_floor, biome_high_m
uniform vec4 colourParams3;  // band_count, bands, flat_sea, has_sea
uniform vec3 seaColour;
uniform float seaShelfDepth; // [m] Flat-sea bathymetry fade; 0 = no shelf tint
uniform float terraceStep;   // [m] authored terrace step; 0 = strata from max_height
uniform float planetRadius;  // [m] base solid-body radius
uniform float waterRadius;   // [m] Mesh-sea sphere; 0 = no water volume
uniform float camAlt;        // [m] camera over that datum, from CPU doubles (#1708)

#include "common/daylight.glsl"
#include "common/haze.glsl"
#include "common/water.glsl"
#include "common/waterfog.glsl"
#include "common/cloudshadow.glsl"
#include "common/noise.glsl"

float sunShadow(float NoL) {
    if (shadowParams.x <= 0.0) return 1.0;
    vec4 sc = shadowVP * vec4(bodyPos0, 1.0);
    vec3 p = vec3(sc.xy / sc.w * 0.5 + 0.5, sc.z / sc.w);
    // Reject z too: past the far plane ref goes negative and empty cells (0)
    // read as casters, shading the far ocean in a camera-following wedge.
    if (any(lessThan(p, vec3(0.0))) || any(greaterThan(p, vec3(1.0)))) {
        return 1.0;
    }
    float bias = shadowParams.y * (1.0 + 2.0 * (1.0 - clamp(NoL, 0.0, 1.0)));
    float ref = p.z + bias;
    vec2 o = vec2(shadowParams.z * 0.5);
    float vis = step(texture(shadowTex, p.xy + vec2(-o.x, -o.y)).r, ref)
              + step(texture(shadowTex, p.xy + vec2( o.x, -o.y)).r, ref)
              + step(texture(shadowTex, p.xy + vec2(-o.x,  o.y)).r, ref)
              + step(texture(shadowTex, p.xy + vec2( o.x,  o.y)).r, ref);
    return vis * 0.25;
}

bool snowStop(vec3 c) {
    float l = dot(c, vec3(0.299, 0.587, 0.114));
    float s = max(c.r, max(c.g, c.b)) - min(c.r, min(c.g, c.b));
    return l > 0.55 && s < 0.22;
}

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
// Landed 512 m tile carries the grain and soil/rock channels; the 65536 m flying
// tile multiplies the hand-made R grain back in at the altitude read.
const float texScaleLanded = 1.0 / 512.0;
const float texScaleFlying = 1.0 / 65536.0;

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
    /* Land veto for the ocean shell: colour+depth writes are off, so the stencil
       mark is the only output. aux0.y is the TRUE ASL, not the sagging mesh radius
       -- that is why the coastline does not step by a cell (#1703). */
    if(seaMask > 0.5) {
        if(aux0.y <= 0.0) discard;
        fragColor = vec4(0.0);
        return;
    }

    vec3 N = normalize(normal0);
    vec3 up = normalize(up0);
    vec3 bNorm = normalize(bodyNormal0);
    float slope = clamp(1.0 - dot(N, up), 0.0, 1.0);
    vec3 sunDir = -lightDirection;          // towards the sun (world)
    vec3 sunB = normalize(transpose(mat3(Normal)) * sunDir);   // body-space

    // Per-pixel colour law: the C++ terrainSurfaceColorH twin, evaluated from the
    // interpolated palette key (aux0), body direction, slope and concavity.
    vec3 pdir = normalize(bodyPos0);
    // Tangent aspect: pole-facing vs sun-facing slope in the local horizontal plane.
    vec3 hN = bNorm - pdir * dot(bNorm, pdir);
    float hNl = length(hN);
    hN = hNl > 1e-4 ? hN / hNl : vec3(0.0);
    vec3 poleAxis = vec3(0.0, pdir.y >= 0.0 ? 1.0 : -1.0, 0.0);
    vec3 pw = poleAxis - pdir * dot(poleAxis, pdir);
    float pwl = length(pw);
    float aspectPole = pwl > 1e-4 ? dot(hN, pw / pwl) : 0.0;
    vec3 sunH = sunB - pdir * dot(sunB, pdir);
    float sHl = length(sunH);
    float sunFace = sHl > 1e-4 ? dot(hN, sunH / sHl) : 0.0;

    // Biome-scale moisture: low-frequency body-space field, wetter near the coast
    // and on pole-facing ground, drier on sun-facing slopes.
    float alt = length(bodyPos0) - colourParams.y;
    float moist = (terrNoise(pdir * 2.2 + vec3(4.1, 2.3, 7.7)) * 0.50
                 + terrNoise(pdir * 7.3 + vec3(9.4, 1.6, 3.2)) * 0.30
                 + terrNoise(pdir * 19.0 + vec3(2.8, 8.1, 5.5)) * 0.20
                 - 0.5) * 2.2 + 0.5;
    float coast = colourParams3.w > 0.5 ? 1.0 - smoothstep(0.0, 600.0, alt) : 0.0;
    moist = clamp(moist + 0.22 * coast + (aspectPole - 0.5 * sunFace) * 0.16,
                  0.0, 1.0);
    float dry = 1.0 - smoothstep(0.40, 0.56, moist);
    float lush = smoothstep(0.52, 0.72, moist);

    bool bands = colourParams3.y > 0.5;
    vec3 base;
    if (bands) {
        float y = clamp(pdir.y, -1.0, 1.0);
        float u = 0.5 + 0.5 * y;
        float x = u * colourParams3.x;
        float v = 1.0 - abs(2.0 * (x - floor(x)) - 1.0);
        base = colourWash(paletteAtH(v), colourParams.z);
    } else if (paletteCount > 0) {
        float tt = aux0.x;
        base = colourWash(paletteAtH(tt), colourParams.z);
        // Aspect-driven snow: near the cold end of the ramp, gentle/pole-facing
        // ground holds snow lower while sun-facing steep faces strip to rock.
        if (snowStop(palette[paletteCount - 1].yzw)) {
            float cold = smoothstep(0.55, 0.85, tt);
            float steep = smoothstep(0.14, 0.42, slope);
            float bias = (0.55 * aspectPole * (1.0 - 0.6 * steep)
                        + 0.35 * (0.5 - steep)
                        - 0.40 * max(sunFace, 0.0) * steep) * 0.12;
            if (cold > 0.0 && abs(bias) > 1e-4) {
                base = colourWash(
                    paletteAtH(clamp(tt + bias * cold, 0.0, 1.0)),
                    colourParams.z);
            }
        }
        if (paletteLatCount > 0 && colourParams.w > 0.0) {
            float latk = clamp(abs(pdir.y), 0.0, 1.0);
            float w = paletteLatWeight(latk, aux0.y);
            if (w > 0.0) {
                base = mix(base, paletteAtLat(latk), w);
            }
        }
        if (colourParams3.w > 0.5 && aux0.y <= 0.0) {
            if (colourParams3.z > 0.5) {
                float shelf = clamp(aux0.w, 0.0, 1.0);
                vec3 shallow = mix(seaColour, vec3(0.30, 0.56, 0.56), 0.45);
                base = mix(seaColour * shelf, shallow,
                           smoothstep(0.74, 1.0, shelf)
                           * 0.55 * step(0.5, seaShelfDepth));
            } else {
                // Mesh sea: the camera can go under the shell, where this floor IS
                // visible and the murk chord works on the colour it lands on.
                float depth = clamp(-aux0.y / max(colourParams.x, 1.0),
                                    0.0, 1.0);
                base = mix(seaColour, seaColour * 0.25, depth);
            }
        }
    } else {
        base = color0.rgb;   // fallback default colour_func already baked
    }

    // Vegetation responds to moisture: dry patches warm toward straw, wet ones
    // deepen toward green. Only green-ish ground moves; rock, snow and sea stay.
    if (!bands) {
        float lumaBase = dot(base, vec3(0.299, 0.587, 0.114));
        float vegness = clamp((base.g - max(base.r, base.b)) * 5.0, 0.0, 1.0);
        vec3 dryCol = mix(base, vec3(0.55, 0.47, 0.26)
                        * (0.65 + 0.55 * lumaBase), 0.85);
        vec3 lushCol = base * vec3(0.78, 1.14, 0.76);
        vec3 veg = mix(base, lushCol, lush * 0.8);
        veg = mix(veg, dryCol, dry * 0.8);
        base = mix(base, veg, vegness);
    }

    vec3 dl = triplanar(bodyPos0, bNorm, texScaleLanded);
    float df = triplanar(bodyPos0, bNorm, texScaleFlying).r;
    float water = waterMask();

    // Slope/curvature material, the shader twin of terrainMaterialColor().
    vec3 rockCol = base;
    vec3 albedo;
    if (bands || paletteCount > 0) {
        float lumaB = dot(base, vec3(0.299, 0.587, 0.114));
        rockCol = mix(base, vec3(lumaB), 0.62) * 0.80
                + vec3(0.035, 0.030, 0.025);
        // Regional rock hue: warm/cool geology fixed in body space.
        float hueN = terrNoise(pdir * 4.7 + vec3(9.2, 1.4, 3.7));
        float warm = smoothstep(0.45, 0.80, hueN);
        float cool = 1.0 - smoothstep(0.20, 0.55, hueN);
        rockCol *= mix(vec3(1.0), vec3(1.14, 1.02, 0.88), warm * 0.55);
        rockCol *= mix(vec3(1.0), vec3(0.90, 0.97, 1.10), cool * 0.45);
        // Sedimentary strata: altitude bands warped a little, faded out once a
        // pixel covers more than a few periods.
        float period = terraceStep > 0.0
            ? max(6.0, terraceStep * 0.12)
            : max(6.0, colourParams.x * 0.0035);
        float warp = terrNoise(pdir * 5.5 + vec3(1.7, 4.3, 8.1));
        float band = sin(alt * (6.28318530718 / period) + warp * 3.0);
        float seam = smoothstep(0.55, 0.95, band);
        float strataFade = smoothstep(1.5, 4.0, period / max(fwidth(alt), 1e-4));
        rockCol *= 1.0 + 0.16 * band * strataFade;
        rockCol *= mix(1.0, 0.78, seam * strataFade);

        float rockW = smoothstep(0.045, 0.18, slope);
        float ao = 1.0 - 0.40 * clamp(aux0.z * 1.2, 0.0, 1.0);
        albedo = clamp(mix(base, rockCol, rockW) * ao, vec3(0.0), vec3(1.0));
    } else {
        albedo = base;
    }

    vec3 flatAlbedo = albedo;
    float luma = dot(flatAlbedo, vec3(0.299, 0.587, 0.114));
    float mx = max(flatAlbedo.r, max(flatAlbedo.g, flatAlbedo.b));
    float mn = min(flatAlbedo.r, min(flatAlbedo.g, flatAlbedo.b));
    float snowish = smoothstep(0.55, 0.82, luma)
                  * (1.0 - clamp((mx - mn) * 3.0, 0.0, 1.0));

    // Talus/scree at slope toes: concave ground on a slope apron gets loose gravel.
    float toe = smoothstep(0.012, 0.10, aux0.z)
              * smoothstep(0.02, 0.08, slope)
              * (1.0 - smoothstep(0.30, 0.55, slope))
              * (1.0 - water) * (1.0 - snowish) * (bands ? 0.0 : 1.0);
    vec3 screeCol = mix(vec3(0.52, 0.48, 0.42), rockCol, 0.35)
                  * (0.86 + 0.28 * dl.b);
    albedo = mix(albedo, screeCol, toe * 0.55);

    // Coast sand + wet swash band. Approximate horizontal distance to the sea
    // line as alt / tan(tilt) so flat lowlands far from water stay land.
    float wet = 0.0;
    if (colourParams3.w > 0.5) {
        float tanTilt = max(sqrt(2.0 * max(slope, 0.0)), 0.02);
        float seaLap = alt > 0.0 ? alt / tanTilt : 0.0;
        wet = (1.0 - water) * (1.0 - smoothstep(0.8, 6.0, seaLap))
            * step(0.0, alt);
        float sand = (1.0 - smoothstep(25.0, 70.0, seaLap))
                   * (1.0 - smoothstep(20.0, 60.0, max(alt, 0.0)))
                   * (1.0 - smoothstep(0.10, 0.30, slope))
                   * (1.0 - water) * (1.0 - snowish)
                   * step(0.0, alt);
        vec3 sandCol = mix(vec3(0.76, 0.70, 0.54), base, 0.20)
                     * (0.88 + 0.24 * dl.g);
        albedo = mix(albedo, sandCol, sand * 0.72);
    }
    albedo *= mix(1.0, 0.62, wet);

    // G noise breaks the rock detail threshold edge.
    float rock = smoothstep(0.045, 0.18, slope + (dl.g - 0.5) * 0.10);

    // Detail normal: the R height gradient, stronger on rock faces.
    vec3 grad = mat3(Normal) * detailGradient(bodyPos0, bNorm, texScaleLanded);
    grad -= dot(grad, N) * N;
    vec3 Nd = normalize(N - grad * ((0.15 + 0.30 * rock) * detailMix));

    // Water rides the rest of the lighting, so its waves perturb the shading
    // normal here rather than only the glint below.
    if(water > 0.0 && waterParams.z > 0.0) {
        // WAVE is a slope now, and 1.0 is the shell's authored 0.035 m/m: one unit
        // for both sea paths, which is the point of sharing the field. It rode the
        // raw field -- 20x this -- which read as the sea going dark, not wavy.
        vec3 wn = mat3(Normal) * waveNormal(bodyPos0, waterTime,
                                            length(fwidth(bodyPos0)));
        wn -= dot(wn, N) * N;
        Nd = normalize(Nd + wn * (waterParams.z * 0.035));
    }

    float sunVis = sunShadow(max(dot(Nd, sunDir), 0.0));

    /* Cloud shadows: exit the cloud shell along the sun ray and read the baked
       coverage deck at that body direction (same equirect layout the deck uses). */
    float cloudVis = 1.0;
    if (cloudParams.x > 0.0) {
        float cover = cloudCoverAlongSun(bodyPos0, sunB, cloudParams.x,
                                         cloudParams.y, cloudTex);
        cloudVis = 1.0 - cloudParams.z * cover;
    }

    float NdotL = dot(sunDir, Nd);
    float sunAlt = dot(up, sunDir);
    // Planet blocks the sun below the local horizon (shadow map is local only);
    // altitude lowers it to -sinDip so peaks still catch a low sun. Occluder is
    // the solid body, or the sea sphere when a sea covers the limb.
    float occluder = colourParams3.w > 0.5
                   ? max(planetRadius, colourParams.y) : planetRadius;
    float obsH = max(length(bodyPos0) - occluder, 0.0);
    float sinDip = sqrt(obsH * (2.0 * occluder + obsH)) / (occluder + obsH);
    float horizonVis = smoothstep(-sinDip - 0.005, -sinDip + 0.005, sunAlt);
    float directVis = sunVis * cloudVis * horizonVis;
    float diffuse = max(NdotL, 0.0) * directVis;

    // Skylight (#1498): the air column lights the ground from the whole dome;
    // airless bodies get only ground bounce, and twilight reaches below the
    // horizon by skyParams.y. docs/terrain.md owns the law.
    float sky = dot(Nd, up) * 0.5 + 0.5;
    vec3 bounce = vec3(0.02, 0.018, 0.015) * smoothstep(-0.02, 0.15, sunAlt);
    vec3 skyTint = mix(vec3(1.0), hazeColor, 0.5);
    float twi = smoothstep(-skyParams.y, 0.3, sunAlt);
    /* The dome stays lit to sunAlt -0.25 while this ramp closes at skyParams.y, so
       dusk is a black plane under a bright sky (#1589). The gate is the dome's own
       day window, which is also what shuts this off past ~13 deg of sun elevation. */
    float duskGate = domeGlow(sunAlt) * (1.0 - skyDay(sunAlt));
    twi = mix(twi, 1.0, duskGate * skyParams.z);
    vec3 ambient = bounce + skyParams.x * twi * skyTint * sky;

    // Detail map: R hand-made grain (darken-only, landed * flying scales), G soil
    // clumps, B rock grain. Snow/ice (bright, neutral base) skips soil variation.
    albedo *= mix(1.0, dl.r * df, 0.4 * detailMix);
    float soilGain = 0.55 * detailMix * (1.0 - rock) * (1.0 - 0.75 * snowish);
    albedo *= mix(1.0, 0.78 + 0.44 * dl.g, soilGain);
    float rockGain = 0.85 * detailMix * rock;
    albedo *= mix(1.0, 0.62 + 0.76 * dl.b, rockGain);

    /* Ground specular (GGX): rough soil barely responds, rock/snow pick up a
       sun lobe, and a wet strip just above the sea line gets a broad sheen. */
    vec3 Vview = normalize(camRel - up0);   // fragment -> camera
    float NoL = max(dot(Nd, sunDir), 0.0);
    float NoV = max(dot(Nd, Vview), 1e-3);
    float rough = mix(0.90, 0.66, rock);
    rough = mix(rough, 0.46, snowish);
    rough = mix(rough, 0.28, wet * 0.8);
    float a = rough * rough;
    float a2 = a * a;
    vec3 Hv = normalize(sunDir + Vview);
    float NoH = max(dot(Nd, Hv), 0.0);
    float VoH = max(dot(Vview, Hv), 0.0);
    float dh = NoH * NoH * (a2 - 1.0) + 1.0;
    float D = a2 / (3.14159265 * dh * dh);
    float kg = (rough + 1.0) * (rough + 1.0) * 0.125;
    float G = (NoL / (NoL * (1.0 - kg) + kg))
            * (NoV / (NoV * (1.0 - kg) + kg));
    float F0 = mix(0.04, 0.055, snowish);
    float F = F0 + (1.0 - F0) * pow(1.0 - VoH, 5.0);
    float spec = clamp(D * G * F / (4.0 * NoL * NoV + 1e-4), 0.0, 8.0);
    vec3 specCol = vec3(1.0, 0.98, 0.94) * (spec * NoL * directVis
                                           * (1.0 - water));

    // Sun glint: the mirror lobe the flat-sea path never had. Tight, and it rides
    // the wave normals -- with WAVE at 0 it mirrors the whole sun as one blaze.
    vec3 glint = vec3(0.0);
    if(water > 0.0 && waterParams.y > 0.0) {
        vec3 V = normalize(up0 - camRel);       // camera -> fragment, body-centred
        vec3 Hs = normalize(sunDir - V);
        glint = vec3(1.0, 0.97, 0.92)
              * (pow(max(dot(Nd, Hs), 0.0), 256.0) * waterParams.y);
    }

    vec3 lit = albedo * (diffuse + ambient) + glint * directVis + specCol;
    /* The medium at the ray's far end is aux0.y, the TRUE ASL the land veto
       discards on, never up0's sagging radius: #1703's lattice came back as murk. */
    const bool camIn = waterRadius > 0.0 && camAlt < 0.0;
    /* Murk first: water is the leg nearer the fragment, and a chord that merely
       clips the shell must not multiply the air's in-scatter away (#1712). */
    if(camIn || (waterRadius > 0.0 && aux0.y <= 0.0)) {
        lit = applyWaterFog(lit, camRel, up0, waterRadius, seaColour, sunDir);
    }
    if(!camIn) {
        lit = applyHaze(lit, up0, sunDir);
    }
    fragColor = vec4(lit, 1.0);
}

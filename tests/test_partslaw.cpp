//
// Parts read the same sky, haze, murk and cloud shadow terrain does (#1770).
//
// The mismatch this guards is legal GLSL: a parts shader with its own light floor
// compiles and renders a hull brighter than the ground at night, and dropping an
// include from partsShader.fs silently removes the medium without a warning. The
// e2e bed can weigh terrain row bands but not a hull's own ambient, so the sharing
// is pinned as text, the same way #1715 pins skylaw.glsl.
//
// Build & run (from repo root) -- also part of `make test`:
//   make test_partslaw
//

#include "tchecks.h"
#include "glslname.h"   // glslStripComments

#include <cstdio>
#include <fstream>
#include <string>

namespace {

std::string slurp(const char *path) {
    std::ifstream f(path);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

std::string nospace(const std::string &s) {
    std::string out;
    for(char c : s) {
        if(c != ' ' && c != '\t' && c != '\n' && c != '\r') { out += c; }
    }
    return out;
}

int occurrences(const std::string &hay, const std::string &needle) {
    int n = 0;
    for(size_t at = hay.find(needle); at != std::string::npos; at = hay.find(needle, at + 1)) {
        n++;
    }
    return n;
}

}   // namespace

int main() {
    const std::string skyRaw = slurp("res/shaders/common/skylight.glsl");
    const std::string sky = glslStripComments(skyRaw);
    const std::string partsRaw = slurp("res/shaders/partsShader.fs");
    const std::string parts = nospace(glslStripComments(partsRaw));
    const std::string partsVs = nospace(glslStripComments(slurp("res/shaders/partsShader.vs")));
    const std::string terrain = nospace(glslStripComments(slurp("res/shaders/terrainShader.fs")));
    const std::string spec = nospace(glslStripComments(slurp("res/shaders/common/specular.glsl")));
    const std::string skylaw = nospace(glslStripComments(slurp("res/shaders/common/skylaw.glsl")));

    CHECK(!sky.empty() && !parts.empty() && !terrain.empty(), "the sources are readable");
    CHECK(occurrences(sky, "vec3 skyAmbient(") == 1, "skylight law defined once");
    CHECK(parts.find("#include\"common/skylight.glsl\"") != std::string::npos,
          "parts include the skylight law");
    CHECK(occurrences(parts, "skyAmbient(") == 1, "parts call it once");
    CHECK(occurrences(terrain, "skyAmbient(") == 1, "terrain calls the same law once");

    CHECK(occurrences(spec, "vec3ggxSunLobe(") == 1, "the GGX sun lobe is defined once");
    CHECK(parts.find("#include\"common/specular.glsl\"") != std::string::npos
          && terrain.find("#include\"common/specular.glsl\"") != std::string::npos,
          "parts and terrain include the shared lobe");
    CHECK(occurrences(parts, "ggxSunLobe(") == 1 && occurrences(terrain, "ggxSunLobe(") == 1,
          "and each calls it once");
    CHECK(parts.find("#include\"common/skylaw.glsl\"") != std::string::npos
          && occurrences(parts, "skyReflect(") == 1,
          "parts mirror the sky through the shared skyReflect");
    CHECK(occurrences(skylaw, "vec3skyReflect(") == 1, "which is defined in skylaw.glsl");
    CHECK(parts.find("mix(vec3(0.04),tex_color.rgb,metal)") != std::string::npos,
          "metal tints F0 from the texture");
    CHECK(parts.find("tex_color.rgb*(1.0-metal)") != std::string::npos,
          "and fades the diffuse term");
    const size_t flatAt = parts.find("if(flatLight>0.0){");
    const size_t elseAt = parts.find("}else{", flatAt == std::string::npos ? 0 : flatAt);
    CHECK(flatAt != std::string::npos && elseAt != std::string::npos && elseAt > flatAt,
          "the editor studio look stays its own branch");
    const std::string flatBranch = (flatAt != std::string::npos && elseAt > flatAt)
        ? parts.substr(flatAt, elseAt - flatAt) : std::string();
    CHECK(flatBranch.find("color=tex_color.rgb*studio;") != std::string::npos
          && flatBranch.find("ggxSunLobe(") == std::string::npos
          && flatBranch.find("skyReflect(") == std::string::npos,
          "which is pure studio light: no world finish leaks in");
    CHECK(parts.find("normalize(camRender-fragRender0)") != std::string::npos,
          "the view vector uses the small render-frame coordinates");

    CHECK(parts.find("#include\"common/haze.glsl\"") != std::string::npos,
          "parts include air haze");
    CHECK(parts.find("#include\"common/waterfog.glsl\"") != std::string::npos,
          "parts include water murk");
    CHECK(parts.find("#include\"common/cloudshadow.glsl\"") != std::string::npos,
          "parts include cloud shadow");
    CHECK(parts.find("applyHaze(") != std::string::npos && parts.find("applyWaterFog(") != std::string::npos,
          "and both mediums are applied");
    CHECK(parts.find("cloudCoverAlongSun(") != std::string::npos,
          "cloud shadow is sampled along the sun ray");

    // The old body-blind floors and the old raw light vector must stay gone.
    CHECK(parts.find("min_light") == std::string::npos
          && parts.find("night_light") == std::string::npos,
          "parts no longer clamp to fixed dark floors");
    CHECK(partsVs.find("fragRel0=fragRender.xyz+envOrigin") != std::string::npos,
          "the vertex shader builds body-relative fragRel from render-frame position");
    CHECK(partsVs.find("fragRender0=fragRender.xyz") != std::string::npos,
          "and passes the small render-frame position for the view vector");
    CHECK(partsVs.find("seaRel0=fragRender.xyz+seaRef") != std::string::npos,
          "and the small sea-relative position from seaRef");
    CHECK(parts.find("dot(seaRel0,normalize(envOrigin))*2.0*waterRadius")
              != std::string::npos,
          "the waterline side test avoids the 6.4e6 m float radius compare (#1708)");

    if(g_failures == 0) {
        std::printf("test_partslaw: all %d checks passed\n", g_checks);
        return 0;
    }
    std::printf("test_partslaw: %d of %d checks failed\n", g_failures, g_checks);
    return 1;
}

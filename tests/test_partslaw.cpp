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

    CHECK(!sky.empty() && !parts.empty() && !terrain.empty(), "the sources are readable");
    CHECK(occurrences(sky, "vec3 skyAmbient(") == 1, "skylight law defined once");
    CHECK(parts.find("#include\"common/skylight.glsl\"") != std::string::npos,
          "parts include the skylight law");
    CHECK(occurrences(parts, "skyAmbient(") == 1, "parts call it once");
    CHECK(occurrences(terrain, "skyAmbient(") == 1, "terrain calls the same law once");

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
    CHECK(partsVs.find("fragRel0=(Normal*vec4(position,1.0)).xyz+envOrigin")
              != std::string::npos,
          "the vertex shader builds body-relative fragRel from envOrigin");
    CHECK(partsVs.find("seaRel0=(Normal*vec4(position,1.0)).xyz+seaRef")
              != std::string::npos,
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

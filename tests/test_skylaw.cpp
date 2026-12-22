//
// One sky law, shared by the two programs that need it (#1715, #1707).
//
// res/shaders/common/skylaw.glsl holds the air shell's surface-view sky colour, and
// the dark cliff along the waterline was what appeared each time one side painted
// the sky for itself: first the dome's horizon ramp had no counterpart in the sea's
// mirror, then the dome's warm star glow had none either. Neither is reachable at
// runtime without a pixel oracle, and the e2e bed cannot even see the mesh sea
// (#1690), so the guard here is textual: both programs reach for the shared law,
// they hand it the same NUMBER OF TERMS (a caller that drops the glow gets a
// silently dimmer mirror), and the retired spellings that drew the cliff stay gone.
//
// Build & run (from repo root) -- also part of `make test`:
//   make test_skylaw
//

#include "tchecks.h"

#include <cstdio>
#include <fstream>
#include <string>

namespace {

std::string slurp(const char *path) {
    std::ifstream f(path);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

int occurrences(const std::string &hay, const std::string &needle) {
    int n = 0;
    for(size_t at = hay.find(needle); at != std::string::npos; at = hay.find(needle, at + 1)) {
        n++;
    }
    return n;
}

/* Top-level arguments of the first `NAME(` call: paren depth and string-blind
   enough for a shader, since only depth decides where an argument ends. */
int argCount(const std::string &src, const std::string &name) {
    size_t at = src.find(name + "(");
    if(at == std::string::npos) { return -1; }
    int depth = 0, args = 0;
    for(size_t i = at + name.size(); i < src.size(); i++) {
        if(src[i] == '(') {
            if(++depth == 1) { args = 1; }
        } else if(src[i] == ')') {
            if(--depth == 0) { break; }
        } else if(src[i] == ',' && depth == 1) { args++; }
    }
    return args;
}

}   // namespace

int main() {
    const std::string law = slurp("res/shaders/common/skylaw.glsl");
    const std::string dome = slurp("res/shaders/atmosphereShader.fs");
    const std::string sea = slurp("res/shaders/oceanShader.fs");

    CHECK(!law.empty() && !dome.empty() && !sea.empty(), "the three sources are readable");
    CHECK(occurrences(law, "vec3 domeSky(") == 1, "the sky law is defined once");
    CHECK(argCount(law, "vec3 domeSky") == 5,
          "and takes up, sun, sky colour, horizon ramp, star glow");

    CHECK(dome.find("#include \"common/skylaw.glsl\"") != std::string::npos,
          "the dome includes it");
    CHECK(sea.find("#include \"common/skylaw.glsl\"") != std::string::npos,
          "the sea includes it");
    CHECK(argCount(dome, "domeSky") == 5, "the dome calls it with every term");
    CHECK(argCount(sea, "domeSky") == 5,
          "the mirror too: a dropped glow dimmer the sunward half by ~40 levels");

    /* The warm star glow is the term the sea was missing. If it reappears spelled
       out in a program, that program has forked the law again. */
    CHECK(occurrences(law, "vec3(1.0, 0.55, 0.30)") == 1, "the glow tint lives in the law");
    CHECK(occurrences(dome, "vec3(1.0, 0.55, 0.30)") == 0, "not in the dome");
    CHECK(occurrences(sea, "vec3(1.0, 0.55, 0.30)") == 0, "not in the sea");

    /* And the two shapes that drew the dark cliff stay dead: the mirror gain keyed
       to the mirrored direction's elevation, and a flat sky constant mirrored at all. */
    CHECK(sea.find("0.65 * reflUp") == std::string::npos,
          "no elevation gain on the mirror: Fresnel already gates it");
    CHECK(sea.find("mix(hazeColor, vec3(1.0), 0.35) * (0.10 + 0.90 * dayUp)")
            == std::string::npos, "no flat sky constant above water");

    if(g_failures == 0) {
        std::printf("test_skylaw: all %d checks passed\n", g_checks);
        return 0;
    }
    std::printf("test_skylaw: %d of %d checks failed\n", g_failures, g_checks);
    return 1;
}

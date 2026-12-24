//
// One sky law, shared by the dome, the sea and parts (#1715, #1707, #1772).
//
// res/shaders/common/skylaw.glsl holds the air shell's surface-view sky colour
// (domeSky) and what a glossy surface mirrors (skyReflect). The dark cliff along the
// waterline appeared each time one side painted the sky for itself: first the dome's
// horizon ramp had no counterpart in the sea's mirror, then the dome's warm star glow
// had none either. Neither is reachable at runtime without a pixel oracle, and the
// e2e bed cannot see the mesh sea at all (#1690), so the guard is textual. What is
// worth pinning is the sharing, not the arity -- a wrong argument count never reaches
// runtime, GLSL will not compile it -- so each program must CALL the law exactly
// once, the mirror's glow term must be measured along refl rather than along the view
// ray (the difference the law's own header names), and the two shapes that drew the
// cliff stay dead. Comments are stripped first: prose that quotes the call is not a
// call, and this repo has already been bitten by a shader loader expanding an
// #include quoted in prose (src/shader.cpp). Whitespace is dropped before matching,
// so a reformat cannot redden a pin that is only asking what the code means.
//
// Build & run (from repo root) -- also part of `make test`:
//   make test_skylaw
//

#include "tchecks.h"
#include "glslname.h"   // glslStripComments

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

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

std::string nospace(const std::string &s) {
    std::string out;
    for(char c : s) {
        if(c != ' ' && c != '\t' && c != '\n' && c != '\r') { out += c; }
    }
    return out;
}

/* Top-level arguments of the first `NAME(` call: only paren depth decides where an
   argument ends, so this is string-blind on purpose (a shader string literal holding
   a comma would need the GLSL lexer, and none of these calls has one). */
std::vector<std::string> callArgs(const std::string &src, const std::string &name) {
    std::vector<std::string> out;
    size_t at = src.find(name + "(");
    if(at == std::string::npos) { return out; }
    int depth = 0;
    std::string cur;
    for(size_t i = at + name.size(); i < src.size(); i++) {
        const char c = src[i];
        if(c == '(') {
            if(++depth == 1) { continue; }
        } else if(c == ')') {
            if(--depth == 0) { out.push_back(cur); return out; }
        } else if(c == ',' && depth == 1) {
            out.push_back(cur); cur.clear(); continue;
        }
        cur += c;
    }
    return out;   // unbalanced: the caller sees too few arguments and says so
}

}   // namespace

int main() {
    const std::string lawRaw = slurp("res/shaders/common/skylaw.glsl");
    const std::string law = glslStripComments(lawRaw);
    const std::string dome = glslStripComments(slurp("res/shaders/atmosphereShader.fs"));
    const std::string sea = glslStripComments(slurp("res/shaders/oceanShader.fs"));
    const std::string parts = glslStripComments(slurp("res/shaders/partsShader.fs"));
    const std::string domeX = nospace(dome), seaX = nospace(sea), partsX = nospace(parts);
    const std::string lawX = nospace(law);

    CHECK(!law.empty() && !dome.empty() && !sea.empty() && !parts.empty(),
          "the four sources are readable");
    CHECK(occurrences(law, "vec3 domeSky(") == 1, "the sky law is defined once");
    CHECK(callArgs(law, "vec3 domeSky").size() == 5,
          "and takes up, sun, sky colour, horizon ramp, star glow");
    CHECK(occurrences(lawX, "vec3skyReflect(") == 1, "the mirror law is defined once");
    CHECK(callArgs(law, "vec3 skyReflect").size() == 5,
          "and takes refl, up, sun, sky colour, atmos");

    CHECK(nospace(dome).find("#include\"common/skylaw.glsl\"") != std::string::npos,
          "the dome includes it");
    CHECK(nospace(sea).find("#include\"common/skylaw.glsl\"") != std::string::npos,
          "the sea includes it");
    CHECK(partsX.find("#include\"common/skylaw.glsl\"") != std::string::npos,
          "parts include it");
    CHECK(occurrences(dome, "domeSky(") == 1, "the dome calls the sky colour, once");
    CHECK(occurrences(law, "domeSky(") == 2, "domeSky calls its own definition and the mirror");
    CHECK(occurrences(sea, "skyReflect(") == 1 && occurrences(parts, "skyReflect(") == 1,
          "sea and parts each call the mirror once");
    CHECK(occurrences(sea, "domeSky(") == 0 && occurrences(parts, "domeSky(") == 0,
          "neither mirrors the sky by hand");

    /* The distinction that made the sunward cliff: the dome's glow is cos^2 toward
       the star along the VIEW ray, and the mirror has to measure it along refl. A
       glow fed from V dims the sunward half by tens of levels and still compiles. */
    CHECK(domeX.find("dot(sunDir,V)") < domeX.find("domeSky(")
          && domeX.find("domeSky(N,sunDir,color,haze,glow)") != std::string::npos,
          "the dome hands its glow window in along V, as the fifth argument");
    const std::string mirror = lawX.substr(lawX.find("vec3skyReflect("));
    CHECK(mirror.find("dot(refl,sunDir)") < mirror.find("glowRef")
          && mirror.find("glowRef") < mirror.find("domeSky("),
          "the mirror measures it along refl before calling");
    /* Pinned as spelled: a rename here is fine, it just has to be a deliberate edit
       to this line rather than a silent drift out of the alpha gate. */
    CHECK(mirror.find("domeSky(up,sunDir,skyColor,1.0-reflUp,glowRef*skyLit)")
            != std::string::npos,
          "gated by the shell's own alpha floor, not mirrored bare");
    CHECK(seaX.find("skyReflect(refl,surfUp,sunDir,hazeColor,atmos)") != std::string::npos,
          "the sea passes its patch zenith and the atmos flag");
    CHECK(partsX.find("skyReflect(refl,up,sunDir,hazeColor,atmos)") != std::string::npos,
          "parts pass their local vertical and the atmos flag");

    /* The warm star glow is the term the sea was missing. Spelled out in a program
       again, that program has forked the law. */
    CHECK(occurrences(lawX, "vec3(1.0,0.55,0.30)") == 1, "the tint lives in the law");
    CHECK(occurrences(domeX, "vec3(1.0,0.55,0.30)") == 0, "not in the dome");
    CHECK(occurrences(seaX, "vec3(1.0,0.55,0.30)") == 0, "not in the sea");
    CHECK(occurrences(partsX, "vec3(1.0,0.55,0.30)") == 0, "not in parts");

    /* The two shapes that drew the dark cliff stay dead: a mirror gain keyed to the
       mirrored direction's elevation, and a flat sky constant mirrored at all -- the
       latter asked only ABOVE water, where the Snell ceiling legitimately spells it. */
    CHECK(seaX.find("0.65*reflUp") == std::string::npos, "no elevation gain on the mirror");
    CHECK(lawX.find("0.65*reflUp") == std::string::npos, "nor in the shared mirror");
    const size_t under = seaX.find("camAlt<0.0");
    CHECK(under != std::string::npos, "the underwater branch is still there to cut at");
    CHECK(seaX.substr(0, under).find("mix(hazeColor,vec3(1.0),0.35)*(0.10+0.90*dayUp)")
            == std::string::npos, "no flat sky constant above water");

    /* The sea has no water-column term, so an alpha below 1 is a window onto what an
       earlier pass left in the pixel: murk read as a coast, space past the floor (#1716).
       Pinned at the write site: folding that 1.0 into a variable must be a deliberate edit. */
    CHECK(occurrences(seaX, "fragColor=") == 1, "the sea writes its fragment exactly once");
    CHECK(seaX.find("fragColor=vec4(color,1.0)") != std::string::npos,
          "and that write is opaque");

    if(g_failures == 0) {
        std::printf("test_skylaw: all %d checks passed\n", g_checks);
        return 0;
    }
    std::printf("test_skylaw: %d of %d checks failed\n", g_failures, g_checks);
    return 1;
}

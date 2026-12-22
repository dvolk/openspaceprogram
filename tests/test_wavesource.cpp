//
// res/shaders/common/water.glsl's wavevector rules, read back off the source.
//
// The file states them in its header, and both times they were stated they were
// already false on the page below: two bands carried exactly (0,0,1), which draws
// rings centred on the pole and pins the sea to the map's frame, while the header
// promised "no band crosses the body axes". A caption cannot be tested at runtime
// without a shader build and a pixel oracle, so parse the literals instead: unit
// length, factors perpendicular (that is what gives a band ONE spectrum line, which
// the px window is keyed to), off the axis, off the equatorial plane, and no two
// bands sharing a direction.
//
// Build & run (from repo root) -- also part of `make test`:
//   make test_wavesource
//

#include "tchecks.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <regex>
#include <string>
#include <vector>

namespace {

using Dir = std::array<double, 3>;

double dot(const Dir &a, const Dir &b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// One band function's `const vec3 NAME = vec3(x, y, z)` literals, in declaration
// order: the file always declares a pair as u then v, on one line.
std::vector<Dir> bandDirs(const std::string &src, const std::string &fn) {
    std::vector<Dir> out;
    const std::string head = "vec3 " + fn + "(";
    const size_t at = src.find(head);
    if(at == std::string::npos) { return out; }
    const size_t open = src.find('{', at);
    const size_t close = src.find('}', open);
    if(open == std::string::npos || close == std::string::npos) { return out; }
    const std::regex lit(R"(=\s*vec3\s*\(\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*\))");
    std::string body = src.substr(open, close - open);
    for(std::smatch m; std::regex_search(body, m, lit); ) {
        out.push_back(Dir{ std::stod(m[1].str()), std::stod(m[2].str()),
                           std::stod(m[3].str()) });
        body = m.suffix().str();
    }
    return out;
}

}   // namespace

int main() {
    std::ifstream f("res/shaders/common/water.glsl");
    const std::string src((std::istreambuf_iterator<char>(f)),
                          std::istreambuf_iterator<char>());
    CHECK(!src.empty(), "the shared wave field is where the shader says it is");

    struct BandFn { const char *fn; int pairs; };
    const std::vector<BandFn> bands = {
        { "waveField", 3 }, { "waveRoll", 1 }, { "waveChop", 1 }, { "waveRipple", 1 },
    };
    std::vector<Dir> all;
    for(const BandFn &b : bands) {
        const std::vector<Dir> d = bandDirs(src, b.fn);
        CHECK((int)d.size() == 2 * b.pairs,
              (std::string("wavevector literals parse out of ") + b.fn).c_str());
        for(int i = 0; i + 1 < (int)d.size(); i += 2) {
            const Dir &u = d[i], &v = d[i + 1];
            CHECK_NEAR(std::fabs(dot(u, u)), 1.0, 2e-3);
            CHECK_NEAR(std::fabs(dot(v, v)), 1.0, 2e-3);
            // perpendicular factors: one spectrum line, so one wavelength to window
            CHECK(std::fabs(dot(u, v)) <= 0.02,
                  (std::string(b.fn) + " keeps its factors perpendicular").c_str());
            for(const Dir &w : { u, v }) {
                CHECK(std::fabs(w[2]) < 0.97,
                      (std::string(b.fn) + " has no factor on the body axis").c_str());
            }
            CHECK(std::fabs(u[2]) > 0.02 || std::fabs(v[2]) > 0.02,
                  (std::string(b.fn) + " is not a pair in the equatorial plane").c_str());
        }
        all.insert(all.end(), d.begin(), d.end());
    }

    // No two factors share a direction: within ~11 degrees they beat into a lattice
    // wherever a pixel undersamples the band (#1706).
    int worst_i = -1, worst_j = -1;
    double worst = 0.0;
    for(size_t i = 0; i < all.size(); i++) {
        for(size_t j = i + 1; j < all.size(); j++) {
            const double d = std::fabs(dot(all[i], all[j]));
            if(d > worst) { worst = d; worst_i = (int)i; worst_j = (int)j; }
        }
    }
    CHECK(worst <= 0.98, "no two wavevectors share a direction");
    if(worst > 0.98) {
        std::printf("  closest pair: [%.3f %.3f %.3f] vs [%.3f %.3f %.3f] dot %.4f"
                    " (%.1f deg)\n", all[worst_i][0], all[worst_i][1], all[worst_i][2],
                    all[worst_j][0], all[worst_j][1], all[worst_j][2], worst,
                    std::acos(std::min(1.0, worst)) * 180.0 / std::acos(-1.0));
    }

    if(g_failures == 0) {
        std::printf("test_wavesource: all checks passed (%d wavevectors)\n",
                    (int)all.size());
        return 0;
    }
    std::printf("test_wavesource: %d of %d checks failed\n", g_failures, g_checks);
    return 1;
}

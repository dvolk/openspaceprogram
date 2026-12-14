#include "terrainaudit.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <string>
#include <vector>

#include "system.h"
#include "terrain.h"
#include "terragen.h"

/* The BUDGET, not the picture: the grid cell a body's deepest patch bakes, against its
   own relief and the source it samples. Facts only -- utils/terrain_audit.py does the
   reading, and docs/terrain-quality.md the argument. */

static const char *kindOf(const TerrainBody *b) {
    if(b->isStar()) { return "star"; }
    if(b->surface.bands) { return "bands"; }
    if(b->surface.heightmap) { return "heightmap"; }
    return "procedural";
}

// A "-" where the law refuses the number, the #726 doctrine: no fake zero.
static const char *ratio(char *buf, size_t n, double num, double den) {
    if(!(den > 0.0) || !std::isfinite(den)) { return "-"; }
    std::snprintf(buf, n, "%.4g", num / den);
    return buf;
}

/* Great-circle planes to cut the body with: three equatorial-ish ones plus an
   inclined one, so no single latitude or a noise fold answers for the corpus. */
static const glm::vec3 kTransectPlane[4][2] = {
    { glm::vec3(1, 0, 0), glm::vec3(0, 1, 0) },
    { glm::vec3(1, 0, 0), glm::vec3(0, 0, 1) },
    { glm::vec3(0, 1, 0), glm::vec3(0, 0, 1) },
    { glm::normalize(glm::vec3(1, 1, 1)), glm::normalize(glm::vec3(1, -2, 1)) },
};

/* Bench-only policy override, so an A/B of the height model costs no JSON edit:
   [,oct=N][,amp=m][,freq=f][,pers=p][,det=m][,len=SPAN][,step=STEP][,sites=N]. The
   header prints what it applied -- a dump that hides its policy is worse than no dump. */
struct TransectOverride {
    int oct = -1;
    float amp = 0.0f, freq = 0.0f, pers = 0.0f, det = 0.0f;
    float len = 0.0f, step = 0.0f;   // span mode: short fine lines, not great circles
    int sites = 8;
    bool any = false;
    std::string label;
};

static TransectOverride readOverride(const std::vector<std::string> &part) {
    TransectOverride o;
    for(size_t k = 1; k < part.size(); k++) {
        const size_t eq = part[k].find('=');
        if(eq == std::string::npos) { continue; }
        const std::string key = part[k].substr(0, eq), val = part[k].substr(eq + 1);
        const char *v = val.c_str();
        if(key == "oct") { o.oct = std::atoi(v); }
        else if(key == "amp") { o.amp = (float)std::atof(v); }
        else if(key == "freq") { o.freq = (float)std::atof(v); }
        else if(key == "pers") { o.pers = (float)std::atof(v); }
        else if(key == "det") { o.det = (float)std::atof(v); }
        else if(key == "len") { o.len = (float)std::atof(v); }
        else if(key == "step") { o.step = (float)std::atof(v); }
        else if(key == "sites") { o.sites = std::atoi(v); }
        else { continue; }
        o.any = true;
        if(!o.label.empty()) { o.label += ","; }
        o.label += key + "=" + val;
    }
    return o;
}

/* Site directions for span mode: a fixed list, so two runs of the same body land on the
   same ground and a policy A/B differs only by its policy. */
static std::vector<glm::vec3> siteDirs(int n) {
    std::vector<glm::vec3> out;
    for(int k = 0; k < n; k++) {
        const double y = 1.0 - 2.0 * ((double)k + 0.5) / (double)n;
        const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double th = 2.5095385 * (double)k;   // golden angle: no lat band clusters
        out.push_back(glm::vec3((float)(r * std::cos(th)), (float)y,
                                (float)(r * std::sin(th))));
    }
    return out;
}

int runTerrainTransect(System &sys, const std::string &spec) {
    int circles = 4, nsamp = 16384;
    std::vector<std::string> part;
    for(size_t from = 0;;) {
        const size_t at = spec.find(',', from);
        part.push_back(spec.substr(from, at == std::string::npos ? at : at - from));
        if(at == std::string::npos) { break; }
        from = at + 1;
    }
    const std::string name = part[0];
    // A leading item holding '=' is a policy override, not a count.
    if(part.size() > 1 && !part[1].empty() && part[1].find('=') == std::string::npos) {
        circles = std::atoi(part[1].c_str());
    }
    if(part.size() > 2 && !part[2].empty() && part[2].find('=') == std::string::npos) {
        nsamp = std::atoi(part[2].c_str());
    }
    circles = std::clamp(circles, 1, 4);
    if(nsamp < 256) { nsamp = 256; }
    const TransectOverride ovr = readOverride(part);

    TerrainBody *b = nullptr;
    for(TerrainBody *c : sys.bodies) {
        if(c->name == name) { b = c; break; }
    }
    if(b == nullptr) {
        printf("[ttrn] no body '%s' in this system. Bodies: %s\n", name.c_str(), "");
        for(TerrainBody *c : sys.bodies) { printf("  %s\n", c->name.c_str()); }
        return 1;
    }

    TerrainParams local;
    if(ovr.any) {
        local = b->params();
        if(ovr.oct > 0) { local.surface.octaves = std::min(ovr.oct, kMaxTerrainOctaves); }
        if(ovr.amp > 0.0f) { local.surface.amplitude = ovr.amp; }
        if(ovr.freq > 0.0f) { local.surface.frequency = ovr.freq; }
        if(ovr.pers > 0.0f) { local.surface.persistence = ovr.pers; }
        if(ovr.det > 0.0f) { local.surface.detail_amplitude = ovr.det; }
    }
    const TerrainParams &tp = ovr.any ? local : b->params();
    const int md = TerrainBody::depthForRadius(tp.radius);
    const float fade_md = terrainDepthFade(md, kGridVerts, tp.surface.frequency);
    const double cell_ang = terrainDepthCellAngle(md, kGridVerts);
    const double datum = tp.seaLevelRadius();
    /* Two modes, one row format. A great circle's step is hundreds of metres on a big
       body, so it cannot hold what a pilot's eye reads; len=/step= cuts short fine lines
       at fixed sites instead. */
    const bool span = ovr.len > 0.0f && ovr.step > 0.0f;
    std::vector<std::pair<glm::vec3, glm::vec3>> cuts;
    double dtheta = 2.0 * std::numbers::pi / (double)nsamp;
    if(span) {
        nsamp = (int)((double)ovr.len / (double)ovr.step);
        if(nsamp < 256) { nsamp = 256; }
        circles = std::clamp(ovr.sites, 1, 16);
        dtheta = (double)ovr.step / (double)tp.radius;   // arc step as an angle
        for(const glm::vec3 &d : siteDirs(circles)) {
            glm::vec3 up = std::fabs(d.z) < 0.9f ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0);
            cuts.push_back({ d, glm::normalize(glm::cross(up, d)) });
        }
    } else {
        for(int c = 0; c < circles; c++) {
            cuts.push_back({ kTransectPlane[c][0], kTransectPlane[c][1] });
        }
    }
    /* Bill a ladder of depths, not just the leaf: fade_md is past surface.octaves on
       every shipped body, so a loss measured only at md is always zero (#1488). */
    int depths[5], nd = 0;
    for(int d = md; d >= 1 && nd < 5; d -= 2) { depths[nd++] = d; }
    printf("[ttrn] v1 body=\"%s\" r=%.0f md=%d cell_ang=%.4e cell_m=%.3f fade_md=%.2f "
           "oct=%d freq=%.3f amp=%.0f pers=%.3f sea=%d mode=%s circles=%d n=%d "
           "dtheta=%.4e step_m=%.2f depths=",
           b->name.c_str(), tp.radius, md, cell_ang, cell_ang * tp.radius, fade_md,
           tp.surface.octaves, tp.surface.frequency, (double)tp.surface.amplitude,
           tp.surface.persistence,
           (tp.surface.has_sea && tp.surface.ocean_mode == OceanMode::Flat),
           span ? "span" : "arc", circles, nsamp, dtheta, dtheta * tp.radius);
    for(int k = 0; k < nd; k++) { printf("%d%s", depths[k], k + 1 < nd ? "," : ""); }
    printf(" ovr=\"%s\"\n", ovr.label.c_str());
    printf("[ttrn] One-D cuts of a 2-D field: a wavelength crosses a cut at an angle, "
           "so the projected spectrum is a slice, not the radial one. Heights are metres "
           "above the mean-sea datum (#404). A step coarser than a cell means the cell "
           "scale is NOT resolved here -- the analyzer dashes those numbers, and a span "
           "dashes wavelengths longer than its own length.\n");
    printf("[ttrn] S circle i asl_full asl@depth...\n");
    for(size_t c = 0; c < cuts.size(); c++) {
        const glm::vec3 &u = cuts[c].first;
        const glm::vec3 &v = cuts[c].second;
        for(int i = 0; i < nsamp; i++) {
            const double a = dtheta * (double)i;
            const float ca = (float)std::cos(a), sa = (float)std::sin(a);
            const glm::vec3 d = ca * u + sa * v;
            printf("[ttrn] S %d %d %.3f", c, i, (double)terrainHeight(d, tp) - datum);
            for(int k = 0; k < nd; k++) {
                const float fade = terrainDepthFade(depths[k], kGridVerts,
                                                    tp.surface.frequency);
                printf(" %.3f", (double)terrainHeightFade(d, tp, fade) - datum);
            }
            printf("\n");
        }
    }
    return 0;
}

int runTerrainAudit(System &sys) {
    printf("[taudit] v1 -- authored + derived geometry budget per body.\n"
           "[taudit] Blind to: what a given camera actually builds (--terrain-log), the\n"
           "[taudit] async builder keeping up, skirts, palette/shading, and that a\n"
           "[taudit] heightmap is a coarse SAMPLE of real ground rather than the ground.\n");
    printf("[taudit] BODY name kind sea r amp peak oct freq pers det hm texel_m "
           "md md_live attached patch_deg cell_m amp_per_cell hm_oversample "
           "relief_pct cells_100m leaves verts_md fade_oct\n");
    for(TerrainBody *b : sys.bodies) {
        const TerrainParams &tp = b->params();
        const Surface &s = tp.surface;
        const double r = tp.radius;
        /* The law and the live tree are two different facts here: max_depth is a
           default until AttachRoot lands, so billing only the live field silently
           audits whichever bodies happened to build first. */
        const int md = TerrainBody::depthForRadius((float)r);
        const int md_live = b->max_depth;
        const int attached = (md_live == md);
        const double patch_ang = 1.2310f / (double)(1 << (md - 1));
        const double cell_ang = terrainDepthCellAngle(md, kGridVerts);
        const double cell_m = cell_ang * r;
        const double fade = terrainDepthFade(md, kGridVerts, s.frequency);
        const double leaves = 6.0 * std::pow(4.0, (double)(md - 1));

        char hm[24] = "-";
        char over[24];
        double texel = 0.0;
        if(s.heightmap) {
            std::snprintf(hm, sizeof hm, "%dx%d", s.heightmap->w, s.heightmap->h);
            texel = 2.0 * std::numbers::pi * r / (double)s.heightmap->w;
        }
        const char *over_s = texel > 0.0 ? ratio(over, sizeof over, texel, cell_m)
                                         : (const char *)"-";
        char apc[24], c100[24];
        printf("[taudit] BODY \"%s\" %s sea=%d r=%.0f amp=%.0f peak=%.0f oct=%d "
               "freq=%.3f pers=%.3f det=%.0f hm=%s texel=%.0f md=%d md_live=%d "
               "attached=%d patch_deg=%.6f cell_m=%.3f amp_per_cell=%s hm_oversample=%s "
               "relief_pct=%.4f cells_100m=%s leaves=%.4g verts_md=%.4g fade=%.2f\n",
               b->name.c_str(), kindOf(b), (s.has_sea && s.ocean_mode == OceanMode::Flat),
               r, (double)s.amplitude, (double)s.authoredPeak(), s.octaves,
               s.frequency, s.persistence, (double)s.detail_amplitude, hm, texel,
               md, md_live, attached, patch_ang * 180.0 / std::numbers::pi, cell_m,
               ratio(apc, sizeof apc, s.amplitude, cell_m), over_s,
               100.0 * (double)s.amplitude / r, ratio(c100, sizeof c100, 100.0, cell_m),
               leaves, leaves * (double)(kGridVerts * kGridVerts), fade);
    }

    /* The whole ladder per body: the cell the fade law reads at every depth, so a
       claim like "depth 6 already resolves everything this body authors" is a lookup
       rather than an argument. */
    for(TerrainBody *b : sys.bodies) {
        const Surface &s = b->params().surface;
        const double r = b->params().radius;
        const int md = TerrainBody::depthForRadius((float)r);
        for(int d = 1; d <= md; d++) {
            const double cell_m = terrainDepthCellAngle(d, kGridVerts) * r;
            printf("[taudit] LAD \"%s\" d=%d cell_m=%.1f patch_m=%.0f fade=%.2f\n",
                   b->name.c_str(), d, cell_m, cell_m * (kGridVerts - 1),
                   terrainDepthFade(d, kGridVerts, s.frequency));
        }
    }
    return 0;
}

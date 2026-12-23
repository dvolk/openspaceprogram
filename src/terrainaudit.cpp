#include "terrainaudit.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "system.h"
#include "equirect.h"    // equirectLonLatDeg: where a measured patch sits
#include "parsenum.h"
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

/* glibc's flockfile/funlockfile have no mingw spelling; UCRT's _lock_file is the
   same per-FILE critical section, so other threads' printf still blocks. */
#if defined(_WIN32)
static void lockStdout()   { _lock_file(stdout); }
static void unlockStdout() { _unlock_file(stdout); }
#else
static void lockStdout()   { flockfile(stdout); }
static void unlockStdout() { funlockfile(stdout); }
#endif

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
   [,oct=N][,amp=m][,freq=f][,pers=p][,det=m][,fine=m][,fineoct=N][,finep=f]
   [,len=SPAN][,step=STEP][,sites=N][,at=SITE_ID][,mesh=D][,meshpatch=N]. The header
   prints what it applied -- a dump that hides its policy is worse than no dump. */
struct TransectOverride {
    int oct = -1;
    float amp = 0.0f, freq = 0.0f, pers = 0.0f, det = 0.0f;
    float len = 0.0f, step = 0.0f;   // span mode: short fine lines, not great circles
    float fine = 0.0f;               // see benchFine below
    int fineoct = 0;
    float finep = 1.0f;              // per-octave weight INSIDE the fine range
    int mesh = 0;                    // see the M rows: what the MESH carries
    int meshpatch = 0;               // patches in a row, so the M profile has length
    int sites = 8;
    /* Cut starts at authored world_buildings ids, one per at=. The golden-angle sites
       land where they land, and low coastal land -- where a near-field band runs into
       base level -- is a small share of the world, so a fixed list can be blind to it. */
    std::vector<std::string> at;
    bool any = false;
    std::string label;
};

static TransectOverride readOverride(const std::vector<std::string> &part, bool &bad) {
    TransectOverride o;
    for(size_t k = 1; k < part.size(); k++) {
        const size_t eq = part[k].find('=');
        if(eq == std::string::npos) {
            if(k <= 2) { continue; }   // NAME,CIRCLES,SAMPLES are positional
            /* A bare word past those two is a typo -- like a comma-separated at= list,
               which the spec's own commas eat. Half an applied ask with the header
               claiming all of it is what this bench refuses. */
            printf("[ttrn] not an override: '%s' -- expected key=value, and a cut list "
                   "inside at= is ';'-separated\n", part[k].c_str());
            bad = true;
            continue;
        }
        const std::string key = part[k].substr(0, eq), val = part[k].substr(eq + 1);
        if(key == "at") {
            size_t asked = 0;
            std::string applied;
            for(size_t from = 0;;) {
                const size_t sc = val.find(';', from);
                const std::string id = val.substr(from,
                                        sc == std::string::npos ? sc : sc - from);
                if(!id.empty()) {
                    asked++;
                    if(std::find(o.at.begin(), o.at.end(), id) == o.at.end()) {
                        o.at.push_back(id);
                        if(!applied.empty()) { applied += ";"; }
                        applied += id;
                    }
                }
                if(sc == std::string::npos) { break; }
                from = sc + 1;
            }
            if(!asked) {
                printf("[ttrn] bad override '%s': name a world_buildings id\n",
                       part[k].c_str());
                bad = true;
                continue;
            }
            if(applied.empty()) { continue; }   // every id here is already in the list
            o.any = true;
            if(!o.label.empty()) { o.label += ","; }
            o.label += "at=" + applied;   // what was applied, not what was typed
            continue;
        }
        /* Reject a value with trailing junk: atoi("12abc")=12 would report a policy in
           the header that the user never asked for, and the whole point of printing
           ovr= is that a dump states its policy. */
        double num = 0.0;
        if(!parseNum(val, &num)) {
            printf("[ttrn] bad override '%s': %s must be a number\n",
                   part[k].c_str(), key.c_str());
            bad = true;
            continue;
        }
        /* Range-check before the int cast and before anything is dropped: a value
           that silently misses its `> 0` gate or overflows the cast leaves a dump
           whose rows are the authored policy while the header claims otherwise. */
        const bool integr = key == "oct" || key == "fineoct" || key == "sites"
                         || key == "mesh" || key == "meshpatch";
        if(integr && !(num >= 1.0 && num <= 2.0e6)) {
            printf("[ttrn] bad override '%s': %s must be a positive whole number\n",
                   part[k].c_str(), key.c_str());
            bad = true;
            continue;
        }
        if(!integr && !(num > 0.0)) {
            printf("[ttrn] bad override '%s': %s must be > 0 (0 means \"do not apply\", "
                   "and a dump must state what WAS applied)\n", part[k].c_str(),
                   key.c_str());
            bad = true;
            continue;
        }
        if(key == "oct") { o.oct = (int)num; }
        else if(key == "amp") { o.amp = (float)num; }
        else if(key == "freq") { o.freq = (float)num; }
        else if(key == "pers") { o.pers = (float)num; }
        else if(key == "det") { o.det = (float)num; }
        else if(key == "fine") { o.fine = (float)num; }
        else if(key == "fineoct") { o.fineoct = (int)num; }
        else if(key == "finep") { o.finep = (float)num; }
        else if(key == "len") { o.len = (float)num; }
        else if(key == "step") { o.step = (float)num; }
        else if(key == "sites") { o.sites = (int)num; }
        else if(key == "mesh") { o.mesh = (int)num; }
        else if(key == "meshpatch") { o.meshpatch = std::min((int)num, 24); }
        else {
            printf("[ttrn] unknown override '%s'\n", key.c_str());
            bad = true;
            continue;
        }
        o.any = true;
        /* Label the APPLIED value, not the typed text: `fineoct=1e12` used to print
           itself as asked while the clamp applied 8. */
        const double got = key == "oct" ? (double)o.oct
                         : key == "fineoct" ? (double)o.fineoct
                         : key == "sites" ? (double)o.sites
                         : key == "mesh" ? (double)o.mesh
                         : key == "meshpatch" ? (double)o.meshpatch
                         : key == "amp" ? o.amp : key == "freq" ? o.freq
                         : key == "pers" ? o.pers : key == "det" ? o.det
                         : key == "fine" ? o.fine : key == "finep" ? o.finep
                         : key == "len" ? o.len : (double)o.step;
        char applied[48];
        std::snprintf(applied, sizeof applied, "%s=%g", key.c_str(), got);
        if(!o.label.empty()) { o.label += ","; }
        o.label += applied;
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
        const double th = 2.39996323 * (double)k;   // golden angle: no lat/az clustering
        out.push_back(glm::vec3((float)(r * std::cos(th)), (float)y,
                                (float)(r * std::sin(th))));
    }
    return out;
}

// A positional count, or -1: atoi("foo")=0 would silently dump one cut. The cap is not fuss:
// a huge sample count runs before the main loop, so --timeout cannot cut it short.
static int readCount(const std::string &s, int max_count) {
    double num = 0.0;
    if(!parseNum(s, &num) || !(num >= 1.0 && num <= (double)max_count)) { return -1; }
    return (int)num;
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
        circles = readCount(part[1], 4);
        if(circles < 0) {
            printf("[ttrn] cut count wants 1..4: '%s'\n", part[1].c_str());
            return 1;
        }
    }
    if(part.size() > 2 && !part[2].empty() && part[2].find('=') == std::string::npos) {
        nsamp = readCount(part[2], 131072);
        if(nsamp < 0) {
            printf("[ttrn] sample count wants 1..131072: '%s'\n", part[2].c_str());
            return 1;
        }
    }
    circles = std::clamp(circles, 1, 4);
    bool bad = false;
    const TransectOverride ovr = readOverride(part, bad);
    if(bad) { return 1; }

    TerrainBody *b = nullptr;
    for(TerrainBody *c : sys.bodies) {
        if(c->name == name) { b = c; break; }
    }
    if(b == nullptr) {
        printf("[ttrn] no body '%s' in this system. Bodies:\n", name.c_str());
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
    if(!std::isfinite(datum) || !std::isfinite(fade_md) || !(tp.surface.frequency > 0.0f)) {
        printf("[ttrn] '%s': non-finite cell/fade (r=%.0f freq=%g), not dumpable\n",
               b->name.c_str(), tp.radius, tp.surface.frequency);
        return 1;
    }
    /* PREDICTED quantum only: #1567 removed the float(radius + relief) ladder, so this
       is what the field USED to sit on (0.06 m Kerbin, 0.5 m Earth). The analyzer
       measures the ladder from the dump's own distinct heights and prints both. */
    const float q = std::nextafterf((float)datum, std::numeric_limits<float>::infinity())
                  - (float)datum;
    /* Two modes, one row format. A great circle's step is hundreds of metres on a big
       body, so it cannot hold what a pilot's eye reads; len=/step= cuts short fine lines
       at fixed sites instead. */
    const bool span = ovr.len > 0.0f && ovr.step > 0.0f;
    if(!ovr.at.empty() && !span) {
        printf("[ttrn] at= needs len= and step=: a named site starts a short fine cut,"
               " not one of the fixed great circles\n");
        return 1;
    }
    std::vector<std::pair<glm::vec3, glm::vec3>> cuts;
    double dtheta = 2.0 * std::numbers::pi / (double)std::max(256, nsamp);
    bool wrapped = false;
    if(span) {
        /* A cut cannot be longer than the body: past one revolution it retraces the
         * same ground and the analyzer would report bands the world does not have.
         * Bound the double before the int cast -- (int)2e12 is UB, not a big n. */
        double n = (double)ovr.len / (double)ovr.step;
        if(n * ((double)ovr.step / (double)tp.radius) > 2.0 * std::numbers::pi) {
            n = 2.0 * std::numbers::pi * (double)tp.radius / (double)ovr.step;
            wrapped = true;
        }
        if(n > 2.0e6) {   // refuse rather than print 100 MB and call it a measurement
            printf("[ttrn] %g samples in one cut: raise step= or lower len=\n", n);
            return 1;
        }
        nsamp = (int)std::max(256.0, n);
        circles = std::clamp(ovr.sites, 1, 16);
        dtheta = (double)ovr.step / (double)tp.radius;   // arc step as an angle
        for(const glm::vec3 &d : siteDirs(circles)) {
            glm::vec3 up = std::fabs(d.z) < 0.9f ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0);
            cuts.push_back({ d, glm::normalize(glm::cross(up, d)) });
        }
        for(const std::string &nm : ovr.at) {
            const WorldBuilding *hit = nullptr;
            for(const WorldBuilding &wb : sys.world_buildings) {
                if(wb.body == b->name && wb.id == nm && !wb.orbital && !wb.air) {
                    hit = &wb;
                    break;
                }
            }
            if(!hit) {
                printf("[ttrn] no surface site '%s' on %s. Ids:\n", nm.c_str(),
                       b->name.c_str());
                for(const WorldBuilding &wb : sys.world_buildings) {
                    if(wb.body == b->name && !wb.orbital && !wb.air) {
                        printf("  %s\n", wb.id.c_str());
                    }
                }
                return 1;
            }
            const glm::vec3 d = glm::vec3(hit->dir());
            glm::vec3 up = std::fabs(d.z) < 0.9f ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0);
            cuts.push_back({ d, glm::normalize(glm::cross(up, d)) });
        }
    } else {
        for(int c = 0; c < circles; c++) {
            cuts.push_back({ kTransectPlane[c][0], kTransectPlane[c][1] });
        }
    }
    const int foct = tp.surface.octaves;
    const int fk = ovr.fineoct > 0 ? std::min(ovr.fineoct, 8) : 4;
    assert(!cuts.empty() && nsamp > 0);
    if((double)cuts.size() * (double)nsamp > 4.0e6) {   // arc mode too, not just span
        printf("[ttrn] %zu rows: raise step= or lower SAMPLES/len= -- this is a "
               "measurement, not a dump of the body\n", cuts.size() * (size_t)nsamp);
        return 1;
    }
    /* A fine band the record cannot sample would alias into every band the analyzer
       reads, and nothing there dashes for that: refuse and name both numbers. */
    if(ovr.fine > 0.0f) {
        const double lam_min_fine = (double)tp.radius
                                  / ((double)tp.surface.frequency
                                     * std::ldexp(1.0, foct + fk));
        if(lam_min_fine < 2.0 * dtheta * (double)tp.radius) {
            printf("[ttrn] fine band reaches %.3g m but step= resolves only %.3g m: "
                   "smaller fineoct= or finer step=\n", lam_min_fine,
                   2.0 * dtheta * (double)tp.radius);
            return 1;
        }
    }
    /* Bill a ladder of depths, not just the leaf: fade_md is past surface.octaves on
       every shipped body, so a loss measured only at md is always zero (#1488). */
    int depths[5], nd = 0;
    for(int d = md; d >= 1 && nd < 5; d -= 2) { depths[nd++] = d; }
    assert(nd > 0);
    printf("[ttrn] v1 body=\"%s\" r=%.0f md=%d cell_ang=%.4e cell_m=%.4g fade_md=%.2f "
           "oct=%d freq=%.3f amp=%.0f pers=%.3f sea=%d sea_m=%.4g mode=%s circles=%d "
           "n=%d dtheta=%.4e step_m=%.4g wrapped=%d q=%.4g depths=",
           b->name.c_str(), tp.radius, md, cell_ang, cell_ang * tp.radius, fade_md,
           tp.surface.octaves, tp.surface.frequency, (double)tp.surface.amplitude,
           tp.surface.persistence,
           (tp.surface.has_sea && tp.surface.ocean_mode == OceanMode::Flat),
           (double)tp.surface.sea_level,
           span ? "span" : "arc", (int)cuts.size(), nsamp, dtheta, dtheta * tp.radius,
           (int)wrapped, (double)q);
    for(int k = 0; k < nd; k++) { printf("%d%s", depths[k], k + 1 < nd ? "," : ""); }
    printf(" ovr=\"%s\"\n", ovr.label.c_str());
    printf("[ttrn] One-D cuts of a 2-D field: a wavelength crosses a cut at an angle, "
           "so the projected spectrum is a slice, not the radial one. Heights are metres "
           "above the mean-sea datum (#404). A step coarser than a cell means the cell "
           "scale is NOT resolved here -- the analyzer dashes those numbers, and a span "
           "dashes wavelengths longer than its own length.\n");
    printf("[ttrn] S circle i asl_full asl@depth...\n");
    if(tp.surface.heightmap) {
        printf("[ttrn] H circle i map_m  (the map alone: no bands, no sea clamp)\n");
    }
    float fades[5];
    for(int k = 0; k < nd; k++) {
        fades[k] = terrainDepthFade(depths[k], kGridVerts, tp.surface.frequency);
    }
    /* benchFine prices a fine term BEFORE the generator changes: same octave
       machinery, one range above `octaves`, cut by the same per-depth fade. A
       procedural body has nothing there today (#1566, and det= is heightmap-only). */
    /* One lock per row: the surfmap and mesh workers printf to the same stdout, and a
       row spliced mid-number parses as a plausible wrong height. */
    lockStdout();
    for(int c = 0; c < (int)cuts.size(); c++) {
        const glm::vec3 &u = cuts[c].first;
        const glm::vec3 &v = cuts[c].second;
        for(int i = 0; i < nsamp; i++) {
            const double a = dtheta * (double)i;
            const float ca = (float)std::cos(a), sa = (float)std::sin(a);
            const glm::vec3 d = ca * u + sa * v;
            double add = 0.0, addf[5];
            for(int k = 0; k < nd; k++) { addf[k] = 0.0; }
            if(ovr.fine != 0.0f) {
                const glm::vec3 nq = (tp.surface.seed_rot * d) * tp.surface.frequency
                                   + terrain_noise_off;
                const float fp = std::max(0.0f, ovr.finep);
                add = ovr.fine * terrainFbmOctaves(nq, foct, foct + fk,
                                                   fp, (float)(foct + fk));
                for(int k = 0; k < nd; k++) {
                    const float cut = std::min(fades[k], (float)(foct + fk));
                    addf[k] = cut > (float)foct ? ovr.fine * terrainFbmOctaves(
                                  nq, foct, foct + fk, fp, cut) : 0.0;
                }
            }
            printf("[ttrn] S %d %d %.6g", c, i,
                   (double)terrainHeight(d, tp) - datum + add);
            for(int k = 0; k < nd; k++) {
                printf(" %.6g", (double)terrainHeightFade(d, tp, fades[k]) - datum
                       + addf[k]);
            }
            printf("\n");
            if(tp.surface.heightmap) {
                /* The map before every band, on the SAME datum as the S rows: the only
                   way a reader can tell real sea from land a band pushed down to it. */
                printf("[ttrn] H %d %d %.6g\n", c, i,
                       (double)tp.surface.heightmap->sample(d)
                       - (double)tp.surface.sea_level);
            }
        }
    }
    /* M rows price the DRAWN surface, not the field: buildGridGeom is the bake the
       renderer uploads, so the mesh's spacing, band-limit and float anchor (#1567) are
       in it. One patch per cut: blind to where the live tree would stop (#1568). */
    if(ovr.mesh > 0) {
        /* Ceiling is the LIVE cap, not the law's md: --terrain-depth is exactly the
           question this probe is for, and at the default the two are the same. */
        const int cap = b->max_depth > 0 ? b->max_depth : md;
        const int D = std::min(ovr.mesh, cap);
        const double cellD = cell_ang * std::pow(2.0, md - D);
        const double half = 0.5 * cellD * (kGridVerts - 1);
        const int mid = kGridVerts / 2;
        const int P = std::max(1, std::min(ovr.meshpatch, 24));
        const int nrow = (P - 1) * (kGridVerts - 1) + kGridVerts;
        printf("[ttrn] M depth=%d cell_m=%.4g patch_m=%.4g nyq_m=%.4g n=%d cap=%d "
               "patches=%d\n", D, cellD * tp.radius, 2.0 * half * tp.radius,
               2.0 * cellD * tp.radius, nrow, cap, P);
        for(int c = 0; c < (int)cuts.size(); c++) {
            for(int k = 0; k < P; k++) {
                // Patch centres step along the CUT's own great circle.
                const double a = dtheta * 0.5 * (double)nsamp
                               + ((double)k - 0.5 * (double)(P - 1)) * 2.0 * half;
                const glm::dvec3 m = std::cos(a) * (glm::dvec3)cuts[c].first
                                   + std::sin(a) * (glm::dvec3)cuts[c].second;
                const glm::dvec3 tg = -std::sin(a) * (glm::dvec3)cuts[c].first
                                    + std::cos(a) * (glm::dvec3)cuts[c].second;
                const glm::dvec3 sd = glm::normalize(glm::cross(m, tg));
                auto corner = [&](double u, double v) {
                    return (glm::vec3)glm::normalize(m + u * half * sd
                                                   + v * half * tg);
                };
                const GridGeom g = buildGridGeom(tp, false, D, corner(-1.0, -1.0),
                                                 corner(1.0, -1.0), corner(1.0, 1.0),
                                                 corner(-1.0, 1.0));
                // Stitch: neighbours share the seam vertex, so only the last patch
                // emits its far edge.
                const int last = (k == P - 1) ? kGridVerts : kGridVerts - 1;
                for(int j = 0; j < last; j++) {
                    const glm::dvec3 p = g.anchor + (glm::dvec3)g.verts[(size_t)j
                                                      + (size_t)kGridVerts * mid].pos;
                    printf("[ttrn] M %d %d %.6g\n", c,
                           k * (kGridVerts - 1) + j, glm::length(p) - datum);
                }
            }
        }
    }
    unlockStdout();
    return 0;
}

int runTerrainAudit(System &sys) {
    printf("[taudit] v1 -- authored + derived geometry budget per body.\n"
           "[taudit] Blind to: what a given camera actually builds (--terrain-log for\n"
           "[taudit] counts, --terrain-mesh for the patch widths at each depth), the\n"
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
        const double cell_ang = terrainDepthCellAngle(md, kGridVerts);
        const double patch_ang = cell_ang * (kGridVerts - 1);   // one spelling, not 1.2310f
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

/* Patches at one depth are not the nominal cell, and the gap is positional (the
   tree roots in 6 cube faces). Bill it from the real tree: a replica of the
   subdivision rules goes stale silently. Measured numbers: docs/terrain-quality.md. */
struct DepthWidths {
    double sum = 0.0, mn = 0.0, mx = 0.0;
    glm::vec3 mn_at, mx_at;     // where on the body those two patches are
    int n = 0;
};

static void walkTree(const GeoPatch *p, std::vector<DepthWidths> &by_depth)
{
    if(!p) { return; }
    assert(p->depth >= 1 && p->depth <= p->body->max_depth);
    if((size_t)p->depth >= by_depth.size()) { by_depth.resize((size_t)p->depth + 1); }
    DepthWidths &w = by_depth[(size_t)p->depth];
    if(!w.n) {
        w.mn = w.mx = p->width_m;
        w.mn_at = w.mx_at = p->centroid;
    }
    else {
        if(p->width_m < w.mn) { w.mn = p->width_m; w.mn_at = p->centroid; }
        if(p->width_m > w.mx) { w.mx = p->width_m; w.mx_at = p->centroid; }
    }
    w.sum += p->width_m;
    w.n++;
    for(GeoPatch *kid : p->kids) { walkTree(kid, by_depth); }
}

void logTerrainMesh(const TerrainBody *b, double t, double cam_r, double deep_off)
{
    std::vector<DepthWidths> by_depth;
    for(GeoPatch *root : b->patches) { walkTree(root, by_depth); }
    const double r = b->params().radius;
    printf("[tmesh] t=%.1fs body=\"%s\" r=%.6g md=%d cam_r=%.6g deep_off=%.6g\n",
           t, b->name.c_str(), r, b->max_depth, cam_r, deep_off);
    for(size_t d = 1; d < by_depth.size(); d++) {
        const DepthWidths &w = by_depth[d];
        if(!w.n) { continue; }
        const double nom = terrainNominalPatchChord((int)d, r);
        double lon_min = 0.0, lat_min = 0.0, lon_max = 0.0, lat_max = 0.0;
        equirectLonLatDeg(glm::dvec3(w.mn_at), lon_min, lat_min);
        equirectLonLatDeg(glm::dvec3(w.mx_at), lon_max, lat_max);
        // A pose samples a neighbourhood: the two ends of the ratio name where on
        // the body this sample came from, so one run cannot be read as the body.
        printf("[tmesh] d=%zu n=%d w_min=%.6g w_mean=%.6g w_max=%.6g nom=%.6g "
               "min_over_nom=%.4f mean_over_nom=%.4f spread=%.4g"
               " at_min=%.2f,%.2f at_max=%.2f,%.2f\n",
               d, w.n, w.mn, w.sum / w.n, w.mx, nom,
               nom > 0.0 && std::isfinite(nom) ? w.mn / nom : 0.0,
               nom > 0.0 && std::isfinite(nom) ? (w.sum / w.n) / nom : 0.0,
               (w.mx - w.mn) / (0.5 * (w.mx + w.mn)),
               lat_min, lon_min, lat_max, lon_max);
    }
    fflush(stdout);
}

/* --ground-colour BODY,LON,LAT[,ASL]: one point's colour split into the height ramp, the
   latitude ramp and the weight between them. The palette law had no pixel witness --
   --look-hist bins luma, not tan from green -- which is how #1633 survived a palette. */
namespace {
std::vector<std::string> probeSplit(const std::string &spec) {
    std::vector<std::string> part;
    for(size_t from = 0;;) {
        const size_t at = spec.find(',', from);
        part.push_back(spec.substr(from, at == std::string::npos ? at : at - from));
        if(at == std::string::npos) { break; }
        from = at + 1;
    }
    return part;
}

/* One lon/lat -> direction for both colour probes. The colour law's jitter multiplies the
   direction by the body radius, so two spellings of one point bill a colour difference
   bigger than the one being measured -- which is what #1638 bills. */
glm::dvec3 probeDir(double lonDeg, double latDeg) {
    constexpr double kRad = std::numbers::pi / 180.0;
    return equirectDir(lonDeg * kRad, latDeg * kRad);
}
}   // namespace

int runGroundColour(System &sys, const std::vector<std::string> &specs) {
    printf("[gcol] v1 rgb = r,g,b in [0,1]. `ground` reads the terrain's own height,"
           " `forced` paints at the ASL given. latk = |sin lat|, the key both ramps"
           " share; latw = latitude ramp's blend weight; fade = m ASL where latw hits"
           " zero AT THIS LATITUDE (0 = no fade line); the ramp line's `cut` is the measured"
           " biome p95 under it and `pin` is --terrain-pal-floor, -1 meaning the law's own"
           " floor stands (the cut, or the top of the terrain where the buckets say polar,"
           " #1634). tt = height-palette key after"
           " the colour jitter; `sea` = the Flat-sea colour repainted it, `sat` = tt left"
           " [0,1] so the height palette sits pinned at an end. A body whose root geometry"
           " was never built warns on its ramp line: the height ramp there is junk.\n");
    std::string told;   // the ramp summary is per body, and specs usually share one
    for(const std::string &spec : specs) {
        const std::vector<std::string> part = probeSplit(spec);
        if(part.size() < 3 || part.size() > 4) {
            printf("[gcol] want BODY,LON,LAT[,ASL]: '%s'\n", spec.c_str());
            return 1;
        }
        double lon = 0.0, lat = 0.0, asl = 0.0;
        if(!parseNum(part[1], &lon) || !parseNum(part[2], &lat)
           || (part.size() == 4 && !parseNum(part[3], &asl))) {
            printf("[gcol] lon, lat and ASL want numbers: '%s'\n", spec.c_str());
            return 1;
        }
        if(!(std::fabs(lat) <= 90.0)) {
            printf("[gcol] lat %g: outside +-90\n", lat);
            return 1;
        }
        /* One number for the echo and one for the trig, like every other angle here. */
        lon = wrapLonDeg(lon);
        lat = wrapSignedDeg(lat);
        TerrainBody *b = nullptr;
        for(TerrainBody *c : sys.bodies) {
            if(c->name == part[0]) { b = c; break; }
        }
        if(b == nullptr) {
            printf("[gcol] no body '%s' in this system. Bodies:\n", part[0].c_str());
            for(TerrainBody *c : sys.bodies) { printf("  %s\n", c->name.c_str()); }
            return 1;
        }
        const TerrainParams &tp = b->params();
        const Surface &s = tp.surface;
        const glm::dvec3 d = probeDir(lon, lat);
        const float latk = std::clamp((float)std::fabs(d.y), 0.0f, 1.0f);
        if(told != b->name) {
            told = b->name;
            printf("[gcol] %s latitude ramp w %.2f fade %.0f polar %.0f cut %.0f pin %.0f"
                   " max_h %.0f stops",
                   b->name.c_str(), s.palette_lat_w, s.palette_lat_alt,
                   s.palette_lat_alt_polar, s.biome_high_m, s.palette_lat_floor,
                   s.max_height);
            for(const PaletteStop &st : s.palette_lat) {
                printf(" %.2f=%.2f,%.2f,%.2f", st.t, st.color.r, st.color.g, st.color.b);
            }
            if(s.max_height <= 1.0f) {
                printf("  WARNING: max_height 1, so this body's root geometry was never"
                       " built: tt, the biome cuts and anything off the height ramp are junk"
                       " here (AttachRoot is what measures them)");
            }
            printf("\n");
        }
        const double datum = tp.seaLevelRadius();
        const bool forced = part.size() == 4;
        double height;
        if(forced) { height = datum + asl; }
        else { height = terrainHeight(d, tp); asl = height - datum; }
        if(s.bands) {
            const glm::vec3 c = terrainSurfaceColorH(d, tp, height);
            printf("[gcol] %s lon %.4g lat %.4g asl %.1f %s painted %.3f,%.3f,%.3f"
                   " banded giant, no height or latitude ramp\n",
                   b->name.c_str(), lon, lat, asl, forced ? "forced" : "ground",
                   c.r, c.g, c.b);
            continue;
        }
        ColourTrace tr;
        glm::vec3 painted = terrainSurfaceColorH(d, tp, height, -1.0f, &tr);
        if (!forced) {
            float mslope = 0.0f, mconc = 0.0f;
            terrainMaterialAt(d, tp, height, mslope, mconc);
            painted = terrainMaterialColor(painted, mslope, mconc);
        }
        float fade = 0.0f;
        const bool ramped = paletteLatWeight(s, latk, 0.0f) > 0.0f;
        if(ramped) { paletteLatWeight(s, latk, (float)asl, &fade); }
        char latbuf[40];
        snprintf(latbuf, sizeof latbuf, "%.3f,%.3f,%.3f", tr.lat_color.r, tr.lat_color.g,
                 tr.lat_color.b);
        printf("[gcol] %s lon %.4g lat %.4g asl %.1f %s latk %.3f painted %.3f,%.3f,%.3f"
               " height %.3f,%.3f,%.3f lat %s latw %.3f fade %.4g tt %.3f biome %s%s\n",
               b->name.c_str(), lon, lat, asl, forced ? "forced" : "ground", latk,
               painted.r, painted.g, painted.b,
               tr.height_color.r, tr.height_color.g, tr.height_color.b,
               ramped ? latbuf : "-", tr.lat_w, fade, tr.tt,
               biomeName(biomeFromAltitude(asl, latk, s)),
               tr.sea ? " sea" : (tr.tt > 1.0f || tr.tt < 0.0f ? " sat" : ""));
    }
    return 0;
}

/* #1638: the same point as the MESH holds it. gridColourMean() is what each patch stored
   as it baked; rebuildGeom() runs that bake again from today's params. The gap is the point. */
int runGroundMesh(System &sys, const std::vector<std::string> &specs) {
    printf("[mcol] v1 rgb = r,g,b in [0,1]. `bake` is the mean vertex colour a patch baked;"
           " `now` is that bake re-run from the params the body publishes now, and bake_d the"
           " biggest channel gap between them -- zero only if the bake saw what the analytic"
           " probes see (max_height, the biome cut). `near` is the colour of the vertex the"
           " RE-BAKE puts nearest the point: the CPU keeps no per-vertex colours, so bake_d"
           " is what licenses reading them as the mesh's. `law` is what the colour law says"
           " AT the point, the same number --ground-colour prints as painted, so law_d is"
           " what the mesh's coarseness costs. A vertex keeps its FULL-height colour while"
           " its relief is band-limited, so law_d bills sampling plus the band-limited"
           " jitter, not the flattening -- and it is not monotone in depth. LEVELS drills that"
           " many levels of column below whatever is already built (#1570's seedColumnTo,"
           " capped at the body's collider_depth), which mutates the tree: probe-only.\n");
    for(const std::string &spec : specs) {
        const std::vector<std::string> part = probeSplit(spec);
        if(part.size() < 3 || part.size() > 4) {
            printf("[mcol] want BODY,LON,LAT[,LEVELS]: '%s'\n", spec.c_str());
            return 1;
        }
        double lon = 0.0, lat = 0.0, lvl = 6.0;
        if(!parseNum(part[1], &lon) || !parseNum(part[2], &lat)
           || (part.size() == 4 && !parseNum(part[3], &lvl))) {
            printf("[mcol] lon, lat and LEVELS want numbers: '%s'\n", spec.c_str());
            return 1;
        }
        if(!(std::fabs(lat) <= 90.0)) {
            printf("[mcol] lat %g: outside +-90\n", lat);
            return 1;
        }
        if(!(lvl >= 0.0 && lvl <= 14.0)) {
            printf("[mcol] LEVELS %g: 0 (read only what is built) to 14\n", lvl);
            return 1;
        }
        lon = wrapLonDeg(lon);
        lat = wrapSignedDeg(lat);
        TerrainBody *b = nullptr;
        for(TerrainBody *c : sys.bodies) {
            if(c->name == part[0]) { b = c; break; }
        }
        if(b == nullptr) {
            printf("[mcol] no body '%s' in this system. Bodies:\n", part[0].c_str());
            for(TerrainBody *c : sys.bodies) { printf("  %s\n", c->name.c_str()); }
            return 1;
        }
        if(!b->ready) {
            printf("[mcol] %s: no root geometry attached yet. The load builds a few bodies"
                   " inline and the rest on workers; --startship on this body puts its root"
                   " up before the probes run\n", b->name.c_str());
            return 1;
        }
        const TerrainParams &tp = b->params();
        printf("[mcol] %s max_h %.0f cut %.0f pin %.0f ramp w %.2f coldepth %d\n",
               b->name.c_str(), tp.surface.max_height, tp.surface.biome_high_m,
               tp.surface.palette_lat_floor, tp.surface.palette_lat_w, b->collider_depth);
        const glm::dvec3 dir = probeDir(lon, lat);
        GeoPatch *root = nullptr;
        for(int i = 0; i < 6; i++) {
            if(b->patches[i] != nullptr && b->patches[i]->holdsDir(dir)) {
                root = b->patches[i];
                break;
            }
        }
        if(root == nullptr) {
            printf("[mcol] %s: no root patch holds lon %g lat %g\n", b->name.c_str(), lon, lat);
            return 1;
        }
        if(lvl > 0.0) { root->seedColumnTo(dir, (int)lvl); }
        const double law_h = terrainHeight(dir, tp);
        float mslope = 0.0f, mconc = 0.0f;
        terrainMaterialAt(dir, tp, law_h, mslope, mconc);
        const glm::vec3 law = terrainMaterialColor(
            terrainSurfaceColorH(dir, tp, law_h, -1.0f), mslope, mconc);
        for(GeoPatch *p = root; p != nullptr; p = p->childHolding(dir)) {
            const GridGeom g = p->rebuildGeom();
            const glm::vec3 now = gridColourMean(g);
            float bd = 0.0f;
            for(int c = 0; c < 3; c++) { bd = std::max(bd, std::fabs(now[c] - p->baked_mean[c])); }
            size_t best = 0;
            double bestDot = -2.0;
            for(size_t i = 0; i < g.verts.size(); i++) {
                // GridGeom verts are anchor-relative: the sphere direction only
                // comes back once the anchor is added again.
                const double dt = glm::dot(dir, glm::normalize((glm::dvec3)g.verts[i].pos
                                                               + g.anchor));
                if(dt > bestDot) { bestDot = dt; best = i; }
            }
            const glm::vec3 nearc = g.verts[best].color;
            float ld = 0.0f;
            for(int c = 0; c < 3; c++) { ld = std::max(ld, std::fabs(law[c] - nearc[c])); }
            const double off_km = b->radius
                * std::acos(std::clamp(bestDot, -1.0, 1.0)) / 1000.0;
            printf("[mcol] %s d=%d w=%.4g km bake %.4f,%.4f,%.4f now %.4f,%.4f,%.4f"
                   " bake_d %.6f near %.3f,%.3f,%.3f @%.4g km law %.3f,%.3f,%.3f law_d %.3f\n",
                   b->name.c_str(), p->depth, p->width_m / 1000.0,
                   p->baked_mean.r, p->baked_mean.g, p->baked_mean.b,
                   now.r, now.g, now.b, bd,
                   nearc.r, nearc.g, nearc.b, off_km, law.r, law.g, law.b, ld);
        }
    }
    return 0;
}

/* #1720: the water share of a body's height distribution, so a datum is one read of a
   quantile instead of a census boot-walk. Same grid and weighting as the biome census,
   elev above the MEAN radius: the quantile row IS the datum a target share needs. */
int runTerrainStats(System &sys, const std::string &want, int width) {
    const int w = std::max(16, width);
    const int h = std::max(8, w / 2);
    bool any = false;
    for(TerrainBody *b : sys.bodies) {
        if(want != "*" && b->name != want) { continue; }
        if(!b->hasClassifiableSurface()) {
            printf("[tstats] %s: skipped -- %s has no solid ground to sample\n",
                   b->name.c_str(), b->isStar() ? "the star" : "a banded world");
            continue;
        }
        any = true;
        const EquirectTrig trig = equirectTrig(w, h);
        const TerrainParams tp = b->params();
        std::vector<std::pair<double, double>> s;   // elev above mean radius, row weight
        s.reserve((size_t)w * h);
        double tot = 0.0, sum = 0.0;
        for(int j = 0; j < h; j++) {
            const double cw = trig.cos_lat[(size_t)j];
            for(int i = 0; i < w; i++) {
                // float, like the census grid (#841): the share row is only the
                // census's number if it reads the same quantised height.
                const float hf = (float)terrainHeight((glm::vec3)equirectDirAt(trig, i, j), tp);
                const double e = (double)hf - (double)b->radius;
                s.emplace_back(e, cw);
                tot += cw;
                sum += e * cw;
            }
        }
        std::sort(s.begin(), s.end(), [](const std::pair<double, double> &a,
                                          const std::pair<double, double> &z) {
            return a.first < z.first; });
        auto quantile = [&](double frac) {
            // The max sits in a sorted walk whose cum can overshoot a near-zero-weight
            // pole row; frac 1.0 takes the max outright instead of interpolating onto it.
            if(frac >= 1.0) { return s.back().first; }
            double cum = 0.0, pe = s.front().first;
            for(const auto &e : s) {
                if(cum + e.second >= frac * tot) {
                    const double f = e.second > 0.0 ? (frac * tot - cum) / e.second : 0.0;
                    return pe + f * (e.first - pe);
                }
                cum += e.second;
                pe = e.first;
            }
            return s.back().first;
        };
        auto share = [&](double datum) {
            double cum = 0.0;
            for(const auto &e : s) {
                if(e.first > datum) { break; }
                cum += e.second;
            }
            return 100.0 * cum / tot;
        };
        printf("[tstats] %s: %dx%d grid, %d samples, cos-lat weighted; elev above the mean"
               " radius: min %.1f  max %.1f  mean %.1f m\n", b->name.c_str(), w, h, w * h,
               s.front().first, s.back().first, sum / tot);
        printf("[tstats]   sea_level for a water share of: 50%% %.1f  90%% %.1f  95%% %.1f"
               "  99%% %.1f  100%% %.1f m\n", quantile(0.50), quantile(0.90), quantile(0.95),
               quantile(0.99), quantile(1.0));
        printf("[tstats]   water share: %.1f%% at a 0 m datum, %.1f%% at the authored %g m"
               " datum\n", share(0.0), share((double)b->surface.sea_level),
               b->surface.sea_level);
    }
    if(!any) {
        printf("[tstats] no body '%s' in this system. Bodies:", want.c_str());
        for(const TerrainBody *b : sys.bodies) { printf(" %s", b->name.c_str()); }
        printf("\n");
        return 1;
    }
    return 0;
}

// surfmap.cpp -- the Surface Map's pixel buffer (the projection + shading
// math is in surfmap.h). One pixel per (lon, lat) of the equirectangular
// grid over the body's ROTATING frame. Runs on the background worker.

#include "surfmap.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "game.h"
#include "system.h"
#include "groundtemp.h"
#include "terrain.h"
#include "insolation.h"
#include "solar.h"


namespace {
// Direction TOWARD the star in `body`'s rotating frame, from whatever the frames hold
// right now. False when there is no terminator (the body IS the star, or no sun).
// The arithmetic is insolation.h's, shared with the calendar and the solar log.
bool sunDirRot(const TerrainBody *body, const TerrainBody *sun,
               glm::dvec3 &dir) {
    if(sun == nullptr || body == sun || body->frame == nullptr
       || sun->frame == nullptr) {
        return false;
    }
    const StarFromBody sv = starFromBody(body->frame->root_pos,
                                        sun->frame->root_pos,
                                        body->frame->getRotFrame()->root_orient);
    if(!sv.valid) { return false; }
    dir = sv.to_sun;
    return true;
}
}   // namespace

TerrainBody *surfmapTargetBody(const Game &g) {
    // Default body = the active ship's parent; a combo pick pins the map.
    if(g.surfmap.body != nullptr) { return g.surfmap.body; }
    if(simWorld().ship != nullptr && simWorld().ship->m_parent != nullptr) { return simWorld().ship->m_parent; }
    return g.sys.home;
}

// Map `body` (default: the active ship's parent): snapshot on the main thread, sweep on
// the worker, publish on the main thread -- a whole map is far too much for one frame.
void surfmapCompute(Game &g) {
    TerrainBody *body = surfmapTargetBody(g);
    if(body == nullptr) { return; }
    const TerrainBody *sun = g.sun;

    const int w = std::max(16, g.args.surfmap_n);
    const int h = std::max(8, w / 2);   // 2:1 equirectangular

    /* Which PICTURE to paint, and at what level (#745). Painting the sea is a picture of
       its own, not a coat over another; only the terminator is a box. */
    const int type = g.surfmap.map_type;
    const bool ocean = (type == kMapGroundOcean);
    const bool want_temp = (type == kMapTemperature);
    const bool want_wind = (type == kMapWind);
    const bool want_biome = (type == kMapBiome);
    /* Read from the table rather than written as "temp or wind", so a new picture is one row
       in kSurfMapTypes and not a new pair of conditions here (#745). */
    const bool want_field = kSurfMapTypes[type].scalar_field;
    /* Is this picture coloured by a LAW instead of the body's palette? When the law has nothing
       to say, the pixels go grey rather than falling back to the albedo (#727). */
    const bool want_law = kSurfMapTypes[type].law_colours;

    /* The terminator at the REQUEST instant, read BEFORE the temperature layer: a world
       with no star has no day side to price. has_sun = there IS a terminator; baked = it
       is applied (the "Sun shading" box), which only drives the log and the shaded means. */
    glm::dvec3 sun_dir = glm::dvec3(0.0);
    const bool has_sun = sunDirRot(body, sun, sun_dir);
    const bool baked = g.surfmap.shade && has_sun;

    /* The third anchor rung needs LIGHT, and the map prices the body's ACTUAL rail while the
       atlas prices the mean orbit -- on an eccentric rail the two dashboards can differ by
       the rail's own spread. */
    double derived_bb = 0.0;
    if(want_temp && has_sun) {
        const SunSample ss = sunSample(sun->star_luminosity, sun->frame->root_pos,
                                       body->frame->root_pos);
        derived_bb = derivedBlackbody_K(ss.flux, body->surface.bond_albedo);
    }
    // has_sun goes in as an input, so the refusal is one decision in one place.
    const TempLayer tl = want_temp ? tempLayerFor(body->surface, derived_bb, has_sun)
                                   : TempLayer{};
    /* The wind profile (#769). Decided here, once, and COPIED into the job: the worker never
       touches a body pointer. A wind needs no sun and no clock, so unlike the temperature
       layer it does not care what instant the map is baked at. */
    const WindLayer wl = want_wind ? windLayerFor(body->surface) : WindLayer{};
    /* The biome layer (#1571) is a yes/no plus a reason. It reads `bands` AND the p75/p95
       region cuts, which AttachRoot moves (#1607), so unlike the wind layer it does care
       when the bake happens. */
    const BiomeLayer bl = want_biome ? biomeLayerFor(body->surface, body->ready)
                                     : BiomeLayer{};

    // The worker colours from THIS snapshot: surface.max_height is applied LATER by
    // AttachRoot on the main thread, so a live per-pixel read would race it.
    const TerrainParams tp = body->params();
    // Hoisted datum: the sea test runs per pixel, and a hand-rolled radius + sea_level
    // there is one more place to get the datum wrong (#406).
    const double sea_r = tp.seaLevelRadius();
    /* Launch sites the overlay marks. Counted here because the worker never touches game
       state; logged so e2e can pin the marker filter. */
    int n_sites = 0;
    for(const StaticBuilding *p : body->pads) {
        // Driven sites have no fixed surface position: neither is a pin here.
        if(p->hasFlag("VAB_LAUNCH_PAD") && !p->driven()) { n_sites++; }
    }
    const bool log = g.args.surfmap_log;
    const std::string body_name = body->name;
    /* Does this picture need the ground's HEIGHT at all? Decided on the main thread because
       #839's cache lookup is main-thread work too and both must agree. The worker takes the
       answer, never the question. A banded body is excluded: its colour answers from the band
       table, so a ground+ocean picture would be one flat sphere in sea_color. */
    const bool want_elev = (want_wind && wl.ok) || (want_temp && tl.ok && tl.relief)
                        || (want_biome && bl.ok)
                        || (!want_field && !tp.surface.bands);
    /* #839: the heights the previous bake sampled, if they were for this body at this size.
       terrainHeight() is the expensive half of the sweep, so re-sampling the same hill is
       most of its cost. A shared_ptr copy out, an immutable grid in: no lock, and a job
       still running holds its own grid. Keyed by name, not pointer. */
    std::shared_ptr<const std::vector<float> > elev_hit;
    double elev_hit_lo = 0.0, elev_hit_hi = 0.0;
    // #1637's attach stamp does not key this grid: heights read no field AttachRoot moves.
    // If that changes, key it by the stamp too, or a re-bake repaints from the old hills.
    if(want_elev && g.surfmap.elev_grid && g.surfmap.elev_w == w && g.surfmap.elev_h == h
       && g.surfmap.elev_name == body_name) {
        elev_hit = g.surfmap.elev_grid;
        elev_hit_lo = g.surfmap.elev_lo;
        elev_hit_hi = g.surfmap.elev_hi;
    }
    const double t_now = simWorld().time;
    const WorldStamp stamp = body->stamp();   // #1637/#1685: which world these pixels answer to
    const int epoch = g.cache_epoch;      // drop the map if the world changes

    g.surfmap.in_flight++;   // the window's "mapping ..." state
    // `g` is captured by REFERENCE only for the continuation; the worker body never
    // touches game state, and Game is non-copyable.
    /* The picture the player just asked for: at priority 0 it waited ~8 s behind the boot's
       Terrain pile, so the window sat on "Mapping the surface ..." (#1657). Named because the
       post's argument list and body run some 570 lines. */
    const double prio = kPrioInteractive;
    g.jobs.post("Surface map", [&g, tp, sea_r, sun_dir, w, h, baked, has_sun, ocean,
                                type, level = g.surfmap.level, want_temp, tl,
                                want_wind, wl, want_biome, bl,
                                want_field, want_law, want_elev,
                                elev_hit, elev_hit_lo, elev_hit_hi,
                                log, n_sites, body_name, t_now, stamp, epoch]()
                -> std::function<void()> {
        // px = the BASE picture; shpx = the terminator as a black overlay,
        // alpha = (1 - shade), so the "Sun shading" box is a free show/hide.
        // sweep_ms: the cost scales as n^2 in --surfmap-n, so the default is measured.
        const auto t_sweep0 = std::chrono::steady_clock::now();
        const size_t npx = (size_t)w * (size_t)h;
        std::vector<unsigned char> px(npx * 4);
        std::vector<unsigned char> shpx(npx * 4);
        double ar = 0.0, ag = 0.0, ab = 0.0;   // base colour means (unshaded)
        double sr = 0.0, sg = 0.0, sb = 0.0;   // displayed (shaded) means
        /* Temperature stats, meaningful only when the base IS a temperature. mean4 is the
           mean taken in T^4 -- the quantity the model conserves -- so it must land on the
           anchor. The MEANS are area-weighted by cos(lat): an equirect grid is uniform in
           (lon, lat), so a pole pixel covers far less ground than an equator one. min/max
           stay unweighted -- extremes, not means. */
        double tmin = 1e30, tmax = -1e30, tsum = 0.0, t4sum = 0.0, tw = 0.0;
        /* [deg] Hour angle of the hottest pixel, east of the subsolar meridian (#794). With no
           lag the answer is 0, so it checks the geometry; with one it IS the feature, and its
           SIGN is what a still picture cannot check. On a body with relief this is the PAINTED
           peak, which the ground's own warmth can pull away from noon. */
        double peak_deg = 0.0;
        /* The T^4 mean with the relief term taken back off (#793): the accumulator the anchor
           theorem owns (<T^4> = anchor^4 speaks of the datum ground), kept checkable now that
           the painted field is not that field. */
        double t4sum_datum = 0.0;
        /* Wind stats, same area weighting as the temperature block above. */
        double wmin = 1e30, wmax = -1e30, wsum = 0.0, wwt = 0.0;
        /* Arrow cells drawn, counted where they are drawn: a wind map whose grid silently
           draws nothing is otherwise invisible. */
        int wind_cells = 0;
        /* [sr] Biome census (#1571): the weighted pixel count per bucket, and the total they are
           a share of. Counted, not derived from the colours, so the log cannot report a bucket the
           picture never painted. */
        double bhist[kBiomeHistN] = {};
        double btot = 0.0;
        /* How many latitude bands the table has, how many rows of arrows were drawn, and which
           row set: too many or too few bands both fall back to the uniform grid, so the counts
           alone cannot say which fired and wind_rows_from= names the path out loud. */
        int wind_bands = 0, wind_arrow_rows = 0;
        bool wind_from_bands = false;
        /* The wind ramp's ends, priced from the elevations the sweep is about to colour rather
           than from the file's rows (#769): colouring against rows spends the whole palette on
           air nobody can stand in. Storing them costs 4 bytes a pixel and buys terrainHeight()
           -- the noise -- running exactly once per pixel; the arrow pass reads this grid.
           `elev_mine` is what THIS bake sampled and is the only thing the continuation
           publishes, so an #839 hit never republishes. */
        std::shared_ptr<std::vector<float> > elev_mine;
        const std::vector<float> *elevs = nullptr;   // whichever grid this bake reads
        double rlo = 0.0, rhi = 0.0;
        /* The temperature ramp's ends, seeded with the LAW's ends, NOT 0: a body with no
           profile gradient never samples a height for the sake of a zero, and seeding 0 there
           flattens the whole sphere to the midpoint colour. */
        double trlo = tl.lo_K, trhi = tl.hi_K;
        double rel_at_lo = 0.0, rel_at_hi = 0.0;
        /* [K] The coldest and warmest relief term anywhere on this grid (#828) -- which is what
           the ramp is priced from, and only equal to the two above when the profile gets no
           warmer as the ground rises. */
        double rel_term_lo = 0.0, rel_term_hi = 0.0;
        /* The grid's trig, once for every pass below (#802): each pass visits every column of
           every row, so the grid needs w + h transcendental evaluations in total, not w*h per
           pass. tests/test_surfmap.cpp is the bit-for-bit guard. */
        const EquirectTrig trig = equirectTrig(w, h);
        /* The wind sites index these tables by (i, j) themselves instead of equirectDirAt,
           which asserts bounds on every read -- so the size invariant is asserted once here,
           for free, rather than per pixel (a mismatch reads a heap neighbour). */
        assert((int)trig.cos_lon.size() == w && (int)trig.cos_lat.size() == h
               && (int)trig.lon_deg.size() == w && (int)trig.lat_deg.size() == h);
        /* cos(lat) is both a row's area weight and the horizontal scale of that row's
           directions, so a non-positive one anywhere is a grid bug to fail on (#844). */
        for(int j = 0; j < h; j++) { assert(trig.cos_lat[(size_t)j] > 0.0); }
        /* terrainHeight() is the expensive half of the sweep, so a pixel needing its height
           twice pays for it once (#793). */
        double elo = 0.0, ehi = 0.0;
        if(want_elev) {
            if(elev_hit) {
                /* #839: some earlier bake sampled this body at this size. The floor and ceiling
                   travel WITH the grid, because the palette ends are priced from them just below
                   -- a hit that forgot them would paint the same ground on a different scale. */
                elevs = elev_hit.get();
                elo = elev_hit_lo; ehi = elev_hit_hi;
            } else {
                auto grid = std::make_shared<std::vector<float> >();
                grid->resize(npx);
                elo = 1e300; ehi = -1e300;
                for(int j = 0; j < h; j++) {
                    for(int i = 0; i < w; i++) {
                        /* #841: the grid stores the height the sampler ANSWERS (m from the body
                           centre), not the elevation above the datum. Every reader subtracts the
                           datum itself, so a cached grid and a fresh sampling are the same float
                           in the same place -- the colour pass below compares this value to
                           sea_r and feeds it to the palette, and re-deriving an absolute height
                           from a stored above-datum float would round twice and could move a
                           coastline or a palette band between a hit and a miss.
                           The cost of that choice is honest to name: the relief and wind readers
                           now subtract in double from a float sitting near the body's radius, so
                           their elevation is quantised at THAT float's ulp (0.0625 m at 600 km)
                           rather than at the ulp of a small above-datum number. Through relief_K
                           that is ~3e-4 K and through the ramp ~1e-7 of a stop -- under every
                           printed digit, and the floor/ceiling they price are unaffected because
                           both are computed in double from this same value. */
                        const float hgt = (float)terrainHeight(
                            (glm::vec3)equirectDirAt(trig, i, j), tp);
                        (*grid)[(size_t)j * w + i] = hgt;
                        const double e = (double)hgt - sea_r;
                        if(e < elo) { elo = e; }
                        if(e > ehi) { ehi = e; }
                    }
                }
                elev_mine = grid;
                elevs = grid.get();
            }
            assert(elevs != nullptr && (size_t)elevs->size() == npx);
            if(want_wind && wl.ok) { windRampEnds(wl.rows, elo, ehi, rlo, rhi); }
            if(want_temp && tl.ok) {
                /* Computed for every relief-bearing body, lagged or not. A LAGGED body's palette
                   comes from the measured field below and overwrites these -- pairing the light
                   end with the tallest mountain invents a place a lagged world never reaches. */
                tempRampEnds(tl, elo, ehi, trlo, trhi);
                rel_at_lo = tl.relief_K(elo);  // 0 at or below the datum (drag.h's flat column)
                rel_at_hi = tl.relief_K(ehi);  // <= 0 while the lapse is negative up there
                reliefRange_K(tl, elo, ehi, rel_term_lo, rel_term_hi);
            }
        }
        /* #794: a lag is a filter along longitude, so the hot end is no longer the law's day end
           and the per-pixel answer is no longer a cosine. One GroundLagRow per latitude (its
           constants are latitude-only), one at() per column, and the kelvin ANSWER -- relief
           already folded in -- kept for the colour pass, so the ramp stays honest on a body that
           has both a lag and relief. Runs only for a body that authored a tau. */
        const bool lag = want_temp && tl.ok && lagTauActive(tl.lag_tau) && has_sun;
        /* has_sun is part of the gate, not decoration: the row model needs a declination. A body
           with no star takes the unlagged path, whose floored cosine reads 0 everywhere. */
        std::vector<float> tlag;
        double sun_lon = 0.0, sun_dec = 0.0, ylo = 0.0, yhi = 0.0;
        if(want_temp && tl.ok && has_sun) {
            /* Where the baked picture's noon is: the same reading the calendar's solar row
               takes, on the same vector the terminator was baked from. No star means no
               meridian, so peak_deg prints as an absence rather than a bearing from nowhere. */
            subsolarLonLat(sun_dir, sun_lon, sun_dec);
        }
        if(lag) {
            tlag.resize(npx);
            ylo = 1e30; yhi = -1e30;
            trlo = 1e30; trhi = -1e30;
            for(int j = 0; j < h; j++) {
                /* trig.lat is the grid's own row angle -- the same expression equirectDirAt
                   builds from -- so the row is defined against the picture itself. */
                const GroundLagRow row = groundLagRow(trig.lat[(size_t)j], sun_dec, tl.lag_tau);
                for(int i = 0; i < w; i++) {
                    const size_t idx = (size_t)j * w + i;
                    const double y = row.at(trig.lon[(size_t)i] - sun_lon);
                    if(y < ylo) { ylo = y; }
                    if(y > yhi) { yhi = y; }
                    const double off = tl.relief_K(want_elev ? (double)(*elevs)[idx] - sea_r
                                                             : 0.0);
                    const float T = (float)groundTemperatureAt(tl.anchor_K, tl.knob, y, off);
                    tlag[idx] = T;
                    /* Extremes taken from the STORED value, so the ramp's ends are bit-for-bit
                       the kelvin the colour pass below reads. */
                    const double Tv = (double)T;
                    if(Tv < trlo) { trlo = Tv; }
                    if(Tv > trhi) { trhi = Tv; }
                }
            }
            /* A unit-mass positive filter of a forcing that never exceeds 1 stays in [0,1]. Out
               of that box is the closed form going wrong, not a bright day. */
            assert(yhi >= ylo && ylo >= 0.0 && yhi <= 1.0 + 1e-9);
        }
        if(want_temp && tl.ok) {
            assert(trhi >= trlo);
            /* A body with NEITHER a height term NOR a lag MUST paint exactly the law's span:
               that is the #793 bug's shape. The pixel-containment check is asserted where the
               pixels are counted, below, because that is the only place that knows what was
               painted. */
            assert(tl.relief || lag || (trlo == tl.lo_K && trhi == tl.hi_K));
        }

        for(int j = 0; j < h; j++) {
            for(int i = 0; i < w; i++) {
                const glm::dvec3 d = equirectDirAt(trig, i, j);
                glm::vec3 c;                 // the base pixel's colour
                if(want_temp && tl.ok) {                    /* Same cosine the terminator overlay
                       uses, through the same law the dossier uses. */
                    const double elev = want_elev ? (double)(*elevs)[(size_t)j * w + i] - sea_r
                                                  : 0.0;
                    const double off = tl.relief_K(elev);   // 0.0 whenever relief is off
                    /* Both paths go through groundTemperatureAt, so the lag is the ONLY
                       difference between them -- and gameui.cpp's cursor readout takes the same
                       pair, keeping a colour and the kelvin beside it one world. */
                    const double T = lag ? (double)tlag[(size_t)j * w + i]
                                         : surfmapGroundT(tl.anchor_K, tl.knob, d, sun_dir, off);
                    // Ramp span: the model's ends moved to the ground being coloured, and for a
                    // lagged body to the kelvin this grid can reach. lo == hi means no swing at
                    // all, so every pixel takes the midpoint -- one honest flat colour rather
                    // than a gradient the eye invents (#726).
                    const double t01 = (trhi > trlo) ? (T - trlo) / (trhi - trlo) : 0.5;
                    unsigned char r = 0, gg = 0, bb = 0;
                    surfmapRamp(t01, r, gg, bb);
                    c = glm::vec3(r / 255.0f, gg / 255.0f, bb / 255.0f);
                    if(T < tmin) { tmin = T; }
                    if(T > tmax) {
                        tmax = T;
                        peak_deg = std::remainder(trig.lon[(size_t)i] - sun_lon,
                                                  2.0 * std::numbers::pi) * 180.0
                               / std::numbers::pi;
                    }
                    const double cw = trig.cos_lat[(size_t)j];   // cos(latitude)
                    tw += cw;
                    tsum += cw * T;
                    t4sum += cw * T * T * T * T;
                    /* The same mean with the relief term taken back off (#793): the anchor
                       theorem is about the datum field, so this must land on the anchor. */
                    if(off != 0.0) {
                        const double Td = T - off;
                        t4sum_datum += cw * Td * Td * Td * Td;
                    } else {
                        t4sum_datum += cw * T * T * T * T;
                    }
                } else if(want_wind && wl.ok) {
                    /* How fast the air moves OVER THIS PIXEL. The altitude windAt() wants is
                       this pixel's ground elevation above the datum -- the same coordinate the
                       aero law reads -- so a mountain pokes into faster air and a basin is not
                       credited with the ridge above it (#769). */
                    const double elev = (double)(*elevs)[(size_t)j * w + i] - sea_r;
                    /* #824: the pixel's place is the grid's own, so it is read from the table
                       rather than recovered per pixel with asin + atan2 + fmod. */
                    const glm::dvec3 wv = windAt(wl.rows, elev,
                                                 trig.lat_deg[(size_t)j],
                                                 trig.lon_deg[(size_t)i]);
                    /* A HORIZONTAL field. The rising component (#767) is deliberately not
                       folded into the speed: a cm/s downdraft painted as wind would read as
                       air moving sideways, which is the wrong news. */
                    const double spd = std::hypot(wv.x, wv.y);
                    unsigned char r = 0, gg = 0, bb = 0;
                    surfmapRamp(surfmapWindT01(spd, rlo, rhi), r, gg, bb);
                    c = glm::vec3(r / 255.0f, gg / 255.0f, bb / 255.0f);
                    if(spd < wmin) { wmin = spd; }
                    if(spd > wmax) { wmax = spd; }
                    const double cw = trig.cos_lat[(size_t)j];   // cos(latitude)
                    wwt += cw;
                    wsum += cw * spd;
                } else if(want_biome && bl.ok) {
                    /* The elevation is the wind branch's own -- grid minus the sea-radius datum --
                       and the law is the HUD's and a science finding's, so the colour, the cursor's
                       word and the finding cannot name three regions for one place (#1571). */
                    const double alt = (double)(*elevs)[(size_t)j * w + i] - sea_r;
                    const float latk = (float)std::fabs(trig.sin_lat[(size_t)j]);
                    const Biome bm = biomeFromAltitude(alt, latk, tp.surface);
                    unsigned char br = 0, bg = 0, bc = 0;
                    biomeColor(bm, br, bg, bc);
                    c = glm::vec3(br / 255.0f, bg / 255.0f, bc / 255.0f);
                    const double cw = trig.cos_lat[(size_t)j];
                    bhist[(int)bm] += cw;
                    btot += cw;
                } else if(want_law) {
                    /* Asked for a temperature this world does not have, so the picture says so.
                       Falling back to the albedo would put a ground picture under a
                       "temperature" label -- the map lying about what it is (#727). */
                    c = glm::vec3(0.34f, 0.34f, 0.34f);
                } else if(want_elev) {
                    /* Ocean map on and at/below sea level: flat sea covers the floor (the same
                       predicate as a Flat-sea body's painted sea_color floor, #193). #841: the
                       height the grid pass already measured does both jobs, so this picture is
                       bit-for-bit what two height samples per pixel gave. */
                    const float hgt = (*elevs)[(size_t)j * w + i];
                    const bool under_sea = ocean && tp.surface.has_sea
                        && (double)hgt <= sea_r;
                    c = under_sea
                        ? seaColorAt(tp.surface, (glm::vec3)d)
                        : terrainSurfaceColorH((glm::vec3)d, tp, hgt);
                } else {
                    // Only a banded body reaches here (see want_elev): its colour comes from
                    // the band table and never reads a height.
                    c = terrainSurfaceColor((glm::vec3)d, tp);
                }
                unsigned char *q = &px[((size_t)j * w + i) * 4];
                q[0] = (unsigned char)(std::min(1.0f, c.r) * 255.0f + 0.5f);
                q[1] = (unsigned char)(std::min(1.0f, c.g) * 255.0f + 0.5f);
                q[2] = (unsigned char)(std::min(1.0f, c.b) * 255.0f + 0.5f);
                q[3] = 255;
                // Overlay: black, alpha = (1 - shade); alpha 0 with no terminator.
                const float f_ov = has_sun ? surfmapShade(d, sun_dir) : 1.0f;
                unsigned char *sq = &shpx[((size_t)j * w + i) * 4];
                sq[0] = sq[1] = sq[2] = 0;
                sq[3] = (unsigned char)((1.0f - f_ov) * 255.0f + 0.5f);
                ar += c.r; ag += c.g; ab += c.b;
                // Log's shaded means reflect what is DISPLAYED (box on + sun).
                const float f_log = baked ? surfmapShade(d, sun_dir) : 1.0f;
                sr += f_log * c.r; sg += f_log * c.g; sb += f_log * c.b;
            }
        }
        if(want_temp && tl.ok) {
            /* THE RAMP SPANS THE PICTURE. On the relief path it holds because tempRampEnds
               prices from the extreme relief TERMS on the grid (reliefRange_K, #828), not the
               terms at the two elevation ends -- equal only while the profile cools with height
               all the way through the terrain. The slack is storage float, not the maths. */
            assert(tw > 0.0);
            assert(tmin >= trlo - 1e-3 && tmax <= trhi + 1e-3);
        }
        /* THE ARROWS (#769) -- the vector half: a speed-coloured field says where the air moves
           HARDER and nothing about WHICH WAY. They go on afterwards, since an arrow is a stroke
           across several base pixels. Sampled on a coarse grid, not a streamline integration.
           The base mean above is taken BEFORE this: those columns describe the field, not ink. */
        if(want_wind && wl.ok) {
            const int stride = std::max(8, w / 32);   // ~32 cells across, whatever the bake size
            const double half = stride * 0.42;        // arrow half-length (SHAFT, not reach)
            /* The HEAD is a fixed fraction of the CELL, not of the shaft: a shaft-proportional
               head lands under a pixel at the default bake and the arrow reads as a crossbar
               rather than a head (#780). Reach = half + head = 0.72 * stride, so oblique winds
               can touch neighbouring ink. */
            const double head = stride * 0.30;
            /* ONE ink for the whole picture, decided here rather than per cell: switching ink
               under a bright cell made a black arrow read as a different KIND of arrow. If the
               yellow stop ever swallows an arrow, darken the STOP rather than switch ink. */
            const unsigned char kr = 245, kg = 248, kb = 255;
            auto put = [&](int xi, int yj, unsigned char r, unsigned char g, unsigned char b) {
                if(xi < 0 || yj < 0 || xi >= w || yj >= h) { return; }
                unsigned char *q = &px[((size_t)yj * w + xi) * 4];
                q[0] = r; q[1] = g; q[2] = b; q[3] = 255;
            };
            auto stroke = [&](double x0, double y0, double x1, double y1) {
                const int n = std::max(1, (int)std::ceil(std::hypot(x1 - x0, y1 - y0)));
                for(int k = 0; k <= n; k++) {
                    const double f = (double)k / (double)n;
                    put((int)std::llround(x0 + (x1 - x0) * f),
                        (int)std::llround(y0 + (y1 - y0) * f), kr, kg, kb);
                }
            };
            /* WHICH rows draw: the rules and the two bounds that fight over them live in
               surfmapArrowRows (surfmap.h), where a test can reach them without a game. This
               pass draws what it returns; the log says which of the two drew. */
            const ArrowRowPlan plan = surfmapArrowRows(wl.rows, h, stride, half, head);
            const std::vector<int> &use_j = plan.from_bands ? plan.rings : plan.grid;
            wind_bands = plan.bands;
            wind_arrow_rows = (int)use_j.size();
            wind_from_bands = plan.from_bands;
            const double ha = 5.0 * std::numbers::pi / 6.0;   // 150 deg back from the tip
            const double ca = std::cos(ha), sa = std::sin(ha);
            for(int j : use_j) {
                for(int i = stride / 2; i < w; i += stride) {
                    const double elev = (double)(*elevs)[(size_t)j * w + i] - sea_r;  // sampled once
                    /* #824: the grid's own place, read from the tables as the scalar pass does. */
                    const glm::dvec3 wv = windAt(wl.rows, elev,
                                                 trig.lat_deg[(size_t)j],
                                                 trig.lon_deg[(size_t)i]);
                    const double spd = std::hypot(wv.x, wv.y);   // the arrow is a ground vector
                    const double cl = trig.cos_lat[(size_t)j];   // cos(latitude)
                    const glm::dvec2 pv = surfmapWindPixelVec(wv.x, wv.y, cl);
                    const double pvl = glm::length(pv);
                    const double t01 = surfmapWindT01(spd, rlo, rhi);
                    wind_cells++;   // every cell draws something: an arrow, or a dot for calm air
                    if(spd <= 0.0 || pvl <= 0.0) {
                        /* Calm air gets a dot, not an arrow: a direction drawn for a wind of
                           zero is a reading the file never gave (#727). */
                        put(i, j, kr, kg, kb);
                        continue;
                    }
                    const glm::dvec2 u = pv * (1.0 / pvl);
                    /* The SHAFT still scales with speed (the magnitude cue), with a floor. The
                       barbs reach back 0.87 * head, so L >= 0.43 * head keeps them off the tail;
                       the floor is 0.8 * head because below that a calm cell reads as a blob. */
                    const double L = std::max(half * (0.35 + 0.65 * t01), head * 0.8);
                    const double x1 = i + u.x * L, y1 = j + u.y * L;
                    stroke(i - u.x * L, j - u.y * L, x1, y1);
                    // A head at the tip: two strokes back at 150 deg.
                    stroke(x1, y1, x1 + (u.x * ca - u.y * sa) * head,
                               y1 + (u.x * sa + u.y * ca) * head);
                    stroke(x1, y1, x1 + (u.x * ca + u.y * sa) * head,
                               y1 + (-u.x * sa + u.y * ca) * head);
                }
            }
        }
        if(log) {
            /* Printed LAST on the line: e2e/run.py reads the optional temp= and wind= tails by
               position, so a column in the middle hides them. */
            const double sweep_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_sweep0).count();
            const bool have_t = want_temp && tl.ok;
            /* A dash is an absent reading, never a zero (#727). Under a temperature or a wind
               map the base colours are RAMP COLOURS, so the albedo columns dash rather than
               averaging the palette. */
            char alb_s[64], shd_s[64];
            if(want_law) {
                snprintf(alb_s, sizeof alb_s, "-");
                snprintf(shd_s, sizeof shd_s, "-");
            } else {
                snprintf(alb_s, sizeof alb_s, "[%.4f %.4f %.4f]",
                         ar / npx, ag / npx, ab / npx);
                snprintf(shd_s, sizeof shd_s, "[%.4f %.4f %.4f]",
                         sr / npx, sg / npx, sb / npx);
            }
            /* seed=/built= are the world stamp (#1685 P0): which generator produced this
               picture, and whether its world was measured. */
            printf("[surfmap] t=%.1fs body=\"%s\" %dx%d map=%s level=%s "
                   "albedo=%s shaded=%s shade=%s ocean=%s sites=%d seed=%.6f built=%d",
                   t_now, body_name.c_str(), w, h, surfMapTypeName(type),
                   surfLevelName((SurfLevel)level), alb_s, shd_s,
                   baked ? "on" : "off", ocean ? "on" : "off", n_sites,
                   stamp.seed, stamp.built);
            if(want_temp) {
                if(have_t) {
                    /* anchor_src names which rung the anchor came from -- the same decision the
                       atlas' row and --solar-log's underfoot_src print (#801). It matters most
                       for the DERIVED rung: the map prices it on the body's LIVE rail and the
                       atlas on its mean orbit, so an eccentric world's two differ. */
                    printf(" temp=[%.2f %.2f %.2f] temp_ends=[%.2f %.2f] temp_ramp=[%.2f %.2f]",
                           tmin, tsum / tw, tmax, tl.lo_K, tl.hi_K, trlo, trhi);
                    /* #794: lag_tau (phase radians, dashes when unstated), peak_deg (degrees east
                       of the subsolar meridian -- a number a case can hold the engine to, whose
                       SIGN a still picture cannot check) and sun_lon (that meridian in the grid's
                       own coordinates). All dash when the question has no answer: no star means
                       no meridian, and a picture with NO span has its hottest pixel decided by
                       scan order. */
                    char lag_s[16], peak_s[24], sun_s[24];
                    if(lagTauAuthored(tl.lag_tau)) {
                        snprintf(lag_s, sizeof lag_s, "%.4f", tl.lag_tau);
                    } else {
                        snprintf(lag_s, sizeof lag_s, "-");
                    }
                    if(has_sun && trhi > trlo) {
                        snprintf(peak_s, sizeof peak_s, "%+.2f", peak_deg);
                    } else {
                        snprintf(peak_s, sizeof peak_s, "-");
                    }
                    if(has_sun) {
                        snprintf(sun_s, sizeof sun_s, "%.2f",
                                 sun_lon * 180.0 / std::numbers::pi);
                    } else {
                        snprintf(sun_s, sizeof sun_s, "-");
                    }
                    printf(" lag_tau=%s peak_deg=%s sun_lon=%s", lag_s, peak_s, sun_s);
                    /* #793, only when there IS relief: the grounds this grid sampled [m above the
                       datum] and what the profile charges at each end [K]. */
                    if(tl.relief) {
                        printf(" relief=[%.0f %.0f %.2f %.2f]", elo, ehi, rel_at_lo, rel_at_hi);
                        /* The two terms the RAMP was actually priced from (#828): they match the
                           pair above while the profile cools with height all the way through the
                           terrain, and diverge under an inversion. */
                        printf(" relief_terms=[%.2f %.2f]", rel_term_lo, rel_term_hi);
                    }
                    printf(" temp_mean4=%.2f datum_mean4=%.2f anchor=%.2f anchor_src=\"%s\"",
                           std::pow(t4sum / tw, 0.25), std::pow(t4sum_datum / tw, 0.25),
                           tl.anchor_K, tl.legend.c_str());
                } else {
                    printf(" temp=- note=\"%s\"", tl.legend.c_str());
                }
            }
            if(want_wind) {
                if(wl.ok) {
                    /* wind= is what the sweep painted (min, area-weighted mean, max) at the GROUND's
                       altitudes; wind_ends= is what the FILE states at its rows; wind_ramp= is the
                       span the PICTURE runs over. The gap between the second and the third is the
                       point: a reader sees how much of the file this picture can show.
                       wind_rows_from= names the row-set path, which the counts alone cannot. */
                    assert(wwt > 0.0);   // every pixel is weighted, and h >= 8 by construction
                    printf(" wind=[%.2f %.2f %.2f] wind_ends=[%.2f %.2f] wind_ramp=[%.2f %.2f]"
                           " wind_rows=%d wind_cells=%d wind_bands=%d wind_arrow_rows=%d"
                           " wind_rows_from=%s",
                           wmin, wsum / wwt, wmax, wl.auth_lo_ms, wl.auth_hi_ms, rlo, rhi,
                           (int)wl.rows.size(), wind_cells, wind_bands, wind_arrow_rows,
                           wind_from_bands ? "bands" : "grid");
                } else {
                    printf(" wind=- note=\"%s\"", wl.legend.c_str());
                }
            }
            if(want_biome) {
                /* biome= is what the picture is made of, by area: altitude buckets plus, where
                   a body authors one, the latitude belts. The census IS the answer to "is this
                   just a heightmap?": the share of pixels that changes name at a bucket seam. */
                char bh_s[128];
                if(bl.ok) {
                    biomeCensus(bhist, btot, bh_s, sizeof bh_s);
                    // A dash owes its reason like every other refused field (#727): an empty
                    // sweep and a census that did not fit the row are different absences, and
                    // e2e/run.py refuses a bare "biome=-" rather than losing the row.
                    if(bh_s[0] == '-' && bh_s[1] == 0) {
                        printf(" biome=- note=\"%s\"", (btot > 0.0)
                                                    ? "the census did not fit the row"
                                                    : "no ground fell in any bucket");
                    } else {
                        printf(" biome=%s", bh_s);
                    }
                } else {
                    printf(" biome=- note=\"%s\"", bl.legend.c_str());
                }
            }
            /* #839: whether this bake SAMPLED the ground's heights or reused the previous bake's
               grid. Placed after every tail and before sweep_ms= because the harness reads the
               tails by position. `-` is an absent QUESTION, not a miss: the picture reads no
               height at all. */
            printf(" elev_cache=%s", want_elev ? (elev_hit ? "hit" : "miss") : "-");
            printf(" sweep_ms=%.1f\n", sweep_ms);
            fflush(stdout);
        }
        // Main-thread continuation (JobRunner::poll): publish the cache (the window
        // uploads it to a texture on a rev change) + clear the "mapping" state.
        std::shared_ptr<std::vector<unsigned char> > ppx =
            std::make_shared<std::vector<unsigned char> >(std::move(px));
        std::shared_ptr<std::vector<unsigned char> > pshpx =
            std::make_shared<std::vector<unsigned char> >(std::move(shpx));
        return [&g, ppx, pshpx, w, h, body_name, type, level, want_temp, tl, want_wind, wl,
                want_biome, bl,
                sun_dir, has_sun, t_now, stamp,
                have_t = (want_temp && tl.ok),
                elev_mine, elo_pub = elo, ehi_pub = ehi,
                epoch]() {
            // Epoch bumped after we posted: this map is for the old world. Drop it --
            // only installSystem aborts jobs (game.cpp).
            if(epoch != g.cache_epoch) {
                if(g.surfmap.in_flight > 0) { g.surfmap.in_flight--; }
                return;
            }
            g.surfmap.px = std::move(*ppx);
            g.surfmap.shade_px = std::move(*pshpx);
            g.surfmap.w = w;
            g.surfmap.h = h;
            g.surfmap.body_name = body_name;
            // What these buffers ARE, as one pair: the window re-bakes when either disagrees
            // with what the player asked for, and its cursor refuses to quote the body on
            // screen while the picture belongs to another (#745).
            g.surfmap.baked_type = type;
            g.surfmap.baked_level = level;
            /* WHEN the picture is from (#746): the request instant, not the landing instant --
               the same stamp --surfmap-log prints, so both describe one bake. */
            g.surfmap.baked_t = t_now;
            g.surfmap.baked_stamp = stamp;
            // The star this picture was baked under, so the cursor quotes the picture's number
            // rather than a fresh sample of a sun that has since moved.
            g.surfmap.baked_sun_dir = sun_dir;
            g.surfmap.baked_sun_valid = has_sun;
            /* Only when there IS a temperature to read: leaving a plausible anchor published
               beside temp_ok=false is how a readout ends up quoting a refused number (#726). */
            g.surfmap.temp_ok = have_t;
            g.surfmap.temp_anchor_K = have_t ? tl.anchor_K : 0.0;
            g.surfmap.temp_knob = have_t ? tl.knob : kEvenShareUnauthored;
            /* ... and the lag those pixels were painted with (#794). The cursor's kelvin has to
               be the colour's kelvin: a lagged picture read through the unlagged law answers a
               noon question about an afternoon picture. */
            g.surfmap.temp_lag_tau = have_t ? tl.lag_tau : kLagTauUnauthored;
            g.surfmap.temp_block = want_temp ? tl.block : std::string();
            /* ... and the word for the case that PAINTS (#858): the cursor's number has to say
               whether it is a published figure, the air's datum, our sun+albedo arithmetic, or a
               SOLVED range. Gated on have_t with the anchor. */
            g.surfmap.temp_rung = have_t ? tl.rung : std::string();
            /* The wind, published the same way: the cursor's m/s has to be the number THIS
               picture's pixels were coloured from. Empty rows and ok=false go together, so
               windAt() never sees the vector its assert refuses. */
            g.surfmap.wind_ok = want_wind && wl.ok;
            g.surfmap.wind_rows = (want_wind && wl.ok) ? wl.rows : std::vector<WindLevel>();
            g.surfmap.wind_block = want_wind ? wl.block : std::string();
            /* The biome picture publishes only its verdict (#1571): the cursor asks the body's own
               law for the word, and needs to know whether THIS picture painted that law at all. */
            g.surfmap.biome_ok = want_biome && bl.ok;
            g.surfmap.biome_block = want_biome ? bl.block : std::string();
            /* #839: the heights this bake sampled join the slot, so the next bake of this body at
               this size paints from them. elo/ehi travel with it -- the palette ends are priced
               from them, not recomputed. AFTER the epoch check: a map for a world that no longer
               exists must not leave its hills in the slot. */
            if(elev_mine) {
                g.surfmap.elev_grid = elev_mine;
                g.surfmap.elev_w = w;
                g.surfmap.elev_h = h;
                g.surfmap.elev_name = body_name;
                g.surfmap.elev_lo = elo_pub;
                g.surfmap.elev_hi = ehi_pub;
            }
            g.surfmap.valid = true;
            g.surfmap.rev++;
            if(g.surfmap.in_flight > 0) { g.surfmap.in_flight--; }
        };
    }, prio);
}

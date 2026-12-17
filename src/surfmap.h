#pragma once
// surfmap.h -- the "Surface Map" window's 2-D projection + shading.
// EQUIRECTANGULAR over the body's ROTATING frame; the direction <-> (lon, lat)
// <-> pixel math lives in equirect.h.

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>         // snprintf: the biome census, so a test can reach it
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "fmt.h"        // lowerCase: a test links only its own .o, so this
                              // header keeps surfMapTypeFromName inline
#include "groundtemp.h"   // the temperature layer's law, and the anchor's rungs
#include "terragen.h"     // Surface: the data the layer decides from
#include "solar.h"        // cosIncidence: the law's ONE floored cosine (#724)

#include "equirect.h"

/* The terminator's light factor, NOT a cosine of the law: a picture wants a soft edge with 30 %
   ambient left in the night, where the temperature law floors at 0 (groundtemp.h). Do not
   merge them. */
inline float surfmapShade(const glm::dvec3 &n, const glm::dvec3 &sun) {
    const double d = glm::dot(n, sun);
    const double t = glm::clamp((d + 0.05) / 0.20, 0.0, 1.0);
    return 0.30f + 0.70f * (float)t;
}

// Consecutive lon samples cross the antimeridian when their difference
// exceeds half a turn (the orbit line must break there).
inline bool surfmapWraps(double lon_prev, double lon_cur) {
    return std::fabs(lon_prev - lon_cur) > std::numbers::pi;
}

/* A MAP TYPE, and the LEVEL of the world it draws (#745). The table below is what the window's
   two combos read, and a new type is one row here plus whatever buffer it publishes in
   SurfmapState. ONE level enum for every type, named "ground": a body's surface and the ground
   under it are one place, so two enum values would be two spellings of it (#636). */
enum SurfMapType {
    kMapGround = 0,         // the albedo sweep: bare ground, no sea painted
    kMapGroundOcean,        // the same sweep with the sea painted over the floor
    kMapTemperature,        // the ground's modelled temperature at this instant (#724)
    kMapWind,               // the air's own motion over this ground (#688's data, #769's picture)
    kMapBiome,              // which named region this ground is (#1571)
    kMapTypeCount
};
enum SurfLevel {
    kLevelGround = 0,     // the ground itself -- today's only level
    kLevelCount
};

struct SurfMapTypeSpec {
    const char *name;             // what the combo offers
    SurfLevel levels[4];          // the levels this type can draw, in menu order
    int n_levels;
    /* Is this picture a SCALAR FIELD coloured by surfmapRamp? Both "paint grey when the field is
       absent" and "the albedo columns dash" read this, rather than a list of today's fields. */
    bool scalar_field;
    /* Does this picture's colour come from a LAW rather than the body's palette? True for the ramp
       fields and for the biome table: the albedo columns would average colours that name things,
       which is a number no reader can check (#1571). */
    bool law_colours;
    /* Do these pixels move when the root terrain build lands? The palette's height span and
       the biome cuts are measured by that walk, so a sheet taken before it is a guess: #1637
       re-takes on the build and #1641 says so on screen. Measured false for the ramp fields. */
    bool needs_build;
};

/* A type with ONE level renders that level as a label rather than as a menu offering a
   single choice: a dropdown that cannot be taken up is a widget lying about a choice. */
// Designated, not positional: six members in a row, and a transposed pair still compiles.
inline constexpr SurfMapTypeSpec kSurfMapTypes[kMapTypeCount] = {
    { .name = "ground",       .levels = { kLevelGround }, .n_levels = 1,
      .scalar_field = false, .law_colours = false, .needs_build = true  },
    { .name = "ground+ocean", .levels = { kLevelGround }, .n_levels = 1,
      .scalar_field = false, .law_colours = false, .needs_build = true  },
    { .name = "temperature",  .levels = { kLevelGround }, .n_levels = 1,
      .scalar_field = true,  .law_colours = true,  .needs_build = false },
    { .name = "wind",         .levels = { kLevelGround }, .n_levels = 1,
      .scalar_field = true,  .law_colours = true,  .needs_build = false },
    { .name = "biome",        .levels = { kLevelGround }, .n_levels = 1,
      .scalar_field = false, .law_colours = true,  .needs_build = true  },
};

/* Does THIS body's sheet of this kind move when the root walk lands? The walk measures
   max_height and the biome cuts, and terrainSurfaceColorH returns before either for a banded
   body (#1641, measured on Jupiter: an identical picture and one wasted sweep). */
inline bool surfmapReadsBuild(int type, const Surface &s) {
    return kSurfMapTypes[type].needs_build && !s.bands;
}
inline constexpr const char *kSurfLevelNames[kLevelCount] = { "ground" };

inline const char *surfMapTypeName(int t) {
    assert(t >= 0 && t < kMapTypeCount);
    return kSurfMapTypes[t].name;
}
inline const char *surfLevelName(SurfLevel l) {
    assert(l >= 0 && l < kLevelCount);
    return kSurfLevelNames[l];
}

/* The map type by the name the combo (and --surfmap-map) uses, or -1. Case-insensitive: the
   table's name is the ONE name and the matcher accepts a sloppy case, not a different word. */
inline int surfMapTypeFromName(const std::string &want) {
    const std::string w = lowerCase(want);
    for(int i = 0; i < kMapTypeCount; i++) {
        if(lowerCase(kSurfMapTypes[i].name) == w) { return i; }
    }
    return -1;
}

/* The colour ramp for a scalar field: t in [0,1], cold to hot. Deliberately NOT a hue rotation:
   five hand-picked stops, mid stops far enough apart that the ramp stays readable where the
   field is FLAT. Endpoints and the "does not stall" property are pinned in
   tests/test_surfmap.cpp. */
inline void surfmapRamp(double t, unsigned char &r, unsigned char &g, unsigned char &b) {
    struct Stop { double t; unsigned char r, g, b; };
    static const Stop kStops[] = {
        { 0.00,  30,  48, 120 },
        { 0.28,  52, 140, 205 },
        { 0.52,  70, 190, 120 },
        { 0.76, 235, 195,  70 },
        { 1.00, 200,  45,  35 },
    };
    const int n = (int)(sizeof(kStops) / sizeof(kStops[0]));
    double c = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    int i = 0;
    while(i < n - 2 && c > kStops[i + 1].t) { i++; }
    const Stop &a = kStops[i], &b_stop = kStops[i + 1];
    const double span = b_stop.t - a.t;
    const double f = span > 0.0 ? (c - a.t) / span : 0.0;
    r = (unsigned char)(a.r + f * (b_stop.r - a.r));
    g = (unsigned char)(a.g + f * (b_stop.g - a.g));
    b = (unsigned char)(a.b + f * (b_stop.b - a.b));
}


/* What the temperature layer can do for a body (#745), decided ONCE per bake on the main
   thread -- the worker gets these numbers, never body pointers. The anchor and the ramp's ends
   come from the SAME helpers the dossier and the solar log use (groundtemp.h), so a map and a
   dossier cannot price one world two ways (#687). `derived_bb` is passed in because only the
   caller knows WHICH instant's light to price: the map prices the actual rail, the atlas its
   mean orbit. */
struct TempLayer {
    bool ok = false;
    double anchor_K = 0.0, knob = kEvenShareUnauthored;
    /* [phase rad] #794: how far this body's ground lags its star. The sentinel and a stated
       0.0 both mean "the ground tracks the light". It rides on the layer because the picture and
       the number beside it are one decision. */
    double lag_tau = kLagTauUnauthored;
    /* [K] The model's night / day ends AT THE DATUM, relief-free on purpose: they are the law's
       ends, tied to the anchor and knob by an identity e2e science/724 checks. The PICTURE's ends
       (which include relief, and move inwards under a lag) are temp_ramp= from the sweep. */
    double lo_K = 0.0, hi_K = 0.0;
    /* #793: the body's OWN air profile, copied for the worker. The ground's height is read against
       this, so a map pixel and the kelvin beside it price the same mountain the same way. */
    std::vector<AtmoLayer> profile;
    double air_top = 0.0;
    /* Is relief worth anything here? False for no physical air and for a profile that never
       lapses, which is also the answer for an airless body -- so the sweep skips a heightfield it
       would only multiply by zero. */
    bool relief = false;
    /* [K] The relief term for one ground elevation [m above the datum]. ONE spelling for the
       sweep and the tests; the cursor and other readouts go through Surface::relief_K. */
    double relief_K(double elev_asl) const {
        return relief ? airProfileOffset_K(profile, air_top, elev_asl) : 0.0;
    }
    /* The sentence for --surfmap-log: the anchor's PROVENANCE when the layer paints (anchor_src=,
       #722's rule that a computed figure announces itself), and the REASON it does not. */
    std::string legend;
    /* The same refusal in three words, for a cramped line: the cursor says `ground - (no swing)`
       rather than a bare dash, so #726's different-absences-different-states rule survives. */
    std::string block;
    /* The mirror for the case that PAINTS (#858): one word naming which rung the anchor came
       from -- "stated" / "air datum" / "DERIVED", or the file's own marker. Empty when `block`
       is not, so the cursor row carries one decision, not two. */
    std::string rung;
};

inline TempLayer tempLayerFor(const Surface &s, double derived_bb, bool has_sun) {
    TempLayer tl;
    tl.knob = s.even_share;
    tl.lag_tau = s.lag_tau;
    const double airT = airDatum_K(s.atmosphere);
    const GroundAnchorRung rung = groundAnchorRung(s.temperature, airT, derived_bb);
    tl.anchor_K = groundAnchor_K(s.temperature, airT, derived_bb);
    // One reason, in the order a reader would ask for it: the window shows this where the map
    // would be, so "no data" and "no ground for there to be data about" read apart (#726).
    if(!has_sun) {
        // Ahead of the others: with no star there is no cosine to put through the law at all.
        tl.legend = "no star in range to light this world";
        tl.block = "no sun";
    } else if(rung == kAnchorNone) {
        tl.legend = "nothing anchors this world's ground: no stated temperature, no air "
                    "datum, no albedo to derive one from";
        tl.block = "no anchor";
    } else if(!evenShareAuthored(tl.knob)) {
        // Reachable now only for a hand-authored file: a dash here is a DECLINED ground, and the
        // sentence says which of the two it is not.
        tl.legend = "no authored swing: this ground has an anchor and no knob, which is a "
                    "decision rather than a gap";
        tl.block = "no swing";
    } else {
        tl.ok = true;
        // A banded world gets a temperature too, and the legend says which level: the file
        // authors its surface AT the 1 bar (#689), so the anchor is a level of that air, not a
        // sea floor nobody can find (#738).
        tl.legend = s.bands
            ? std::string("the 1 bar level, not a sea floor: ")
                  + groundAnchorSource(rung, s.temperature_src)
            : groundAnchorSource(rung, s.temperature_src);
        // Set in the branch that paints, so `block` and `rung` can never both be non-empty.
        tl.rung = groundAnchorRungShort(rung, s.temperature_src);
    }
    if(tl.ok) {
        tl.lo_K = groundTemperature(tl.anchor_K, tl.knob, 0.0);
        tl.hi_K = groundTemperature(tl.anchor_K, tl.knob, 1.0);
        /* #793: the profile this body's ground stands in, gated by Surface::reliefOn() so the
           sweep does not sample a heightfield for a term that would be zero. */
        tl.relief = s.reliefOn();
        if(tl.relief) {
            tl.profile = s.atmosphere.layers;
            tl.air_top = s.atmosphere.top();
        }
    }
    return tl;
}

/* [K] The coldest and warmest relief term over the elevations the sweep colours (#828); the
   kink sampling itself is terragen.h:airProfileOffsetRange_K, which the loader's 0 K guard uses
   too, so the palette and that guard cannot price one world two ways.

   It exists because the cheaper rule -- "the coldest term is the one on the highest ground" --
   is only true while every lapse under the terrain is negative. It holds for every shipped body:
   the tallest ground any bake in the e2e logs reaches is 5.2 km (Earth's relief=[0 5188]; Kerbin
   4152 m, Duna 2195 m) and the shallowest authored warming in either catalogue begins at 20.1 km
   (Earth's level based at 20063 m), so relief_terms still reads exactly [-7.68 0.00] on Duna and
   no shipped palette moved. But it is not a law. A world authored with a warm level below its own
   peak -- an inversion, a plateau under a stratospheric deck -- has its coldest ground somewhere
   mid-slope, and pricing the palette from the two ends opens the ramp below anything the law can
   reach: every colder pixel then clamps to the ramp's first stop, which is a band of one colour
   where the numbers disagree. That is #745's bug class again -- a colour that argues with a
   figure. */
inline void reliefRange_K(const TempLayer &tl, double elev_lo, double elev_hi,
                          double &rel_lo, double &rel_hi) {
    if(!tl.relief) { rel_lo = rel_hi = 0.0; return; }
    airProfileOffsetRange_K(tl.profile, tl.air_top, elev_lo, elev_hi, rel_lo, rel_hi);
}

/* [K] The temperature ramp's ends for one body's GROUND (#793): the law's two ends moved by what
   the profile charges across the highest and lowest ground the sweep will colour. The coldest
   reachable pixel is the night end carrying the COLDMOST relief term anywhere on the grid, not
   the one at the lowest elevation. */
inline void tempRampEnds(const TempLayer &tl, double elev_lo, double elev_hi,
                         double &ramp_lo_K, double &ramp_hi_K) {
    double rel_lo = 0.0, rel_hi = 0.0;
    reliefRange_K(tl, elev_lo, elev_hi, rel_lo, rel_hi);
    ramp_lo_K = tl.lo_K + rel_lo;
    ramp_hi_K = tl.hi_K + rel_hi;
    // >= 0, not > 0: even_share 0 gives a 0 K night end, and a NEGATIVE end is the data guard.
    assert(ramp_lo_K <= ramp_hi_K && ramp_lo_K >= 0.0);
}

/* [K] The temperature the map paints in ONE direction: the same arithmetic the sweep runs per
   pixel and the cursor readout runs, so the number beside a pixel IS that pixel's number. Both
   vectors go onto the unit sphere first -- a direction is a BEARING and its length must not
   reach the law, or an over-long vector prices as several times the cosine of its angle. A
   zero-length vector stays zero. `relief_K` is this point's relief term, or 0.0 at the datum. */
inline double surfmapGroundT(double anchor_K, double even_share, glm::dvec3 dir,
                             glm::dvec3 sun_dir, double relief_K) {
    const double dir_len2 = glm::dot(dir, dir);    // length2 would need glm/gtx/norm.hpp
    if(dir_len2 > 0.0) { dir *= 1.0 / std::sqrt(dir_len2); }
    const double sun_len2 = glm::dot(sun_dir, sun_dir);
    if(sun_len2 > 0.0) { sun_dir *= 1.0 / std::sqrt(sun_len2); }
    return groundTemperatureAt(anchor_K, even_share, cosIncidence(dir, sun_dir), relief_K);
}

/* What the WIND layer can do for a body (#769), decided once per bake on the main thread.
   The ramp's ends are NOT here: the authored rows span the altitudes the FILE names, while the
   picture is coloured over the altitudes the GROUND reaches, and those are not the same span.
   So windRampEnds() prices it once the sweep knows the ground's floor and ceiling, and both
   spans go to --surfmap-log (wind_ends= the file's, wind_ramp= the picture's). */
struct WindLayer {
    bool ok = false;
    // The authored profile, copied for the worker. windAt() asserts non-empty, so this is only
    // read when ok is true.
    std::vector<WindLevel> rows;
    double auth_lo_ms = 0.0, auth_hi_ms = 0.0;   // slowest / fastest ROW (|east, north|)
    std::string legend;                 // the sentence for --surfmap-log's note=
    /* The same refusal in three words (`wind - (no air)`): a world with no sky and a world whose
       file states a still sky are different news (#726). */
    std::string block;
};

inline WindLayer windLayerFor(const Surface &s) {
    WindLayer wl;
    /* "Is there air?" is AtmosphereParams::physical(), NOT enabled: enabled means "draw a limb
       glow", and Io and Triton ship render fields with no profile at all. Asking the rim would
       give "nothing to blow" and "air stands still" the same words (#726). */
    if(!s.atmosphere.physical()) {
        wl.legend = s.atmosphere.enabled
            ? "no air on this world: the file gives it a render rim and nothing to blow"
            : "no air on this world: there is nothing to blow";
        wl.block = "no air";
    } else if(!s.atmosphere.has_wind()) {
        // "No wind authored" is different news from the no-air branch above. The roster of bodies
        // that DO author rows is tests/test_scenarios.cpp:kWindsAuthored.
        wl.legend = "this world's file states no wind: its air is authored still";
        wl.block = "no wind";
    } else {
        wl.ok = true;
        wl.rows = s.atmosphere.wind;
        wl.auth_lo_ms = wl.auth_hi_ms = std::hypot(wl.rows.front().east,
                                                   wl.rows.front().north);
        for(const WindLevel &r : wl.rows) {
            const double sp = std::hypot(r.east, r.north);
            if(sp < wl.auth_lo_ms) { wl.auth_lo_ms = sp; }
            if(sp > wl.auth_hi_ms) { wl.auth_hi_ms = sp; }
        }
    }
    /* A refusal with an empty reason is a dash wearing the shape of an explanation (#726), so an
       authoring bug crashes rather than paints. */
    assert(wl.ok || (!wl.legend.empty() && !wl.block.empty()));
    return wl;
}

/* The speed ramp's ends for one body's GROUND (#769): the slowest and fastest windAt() can answer
   anywhere between the lowest and highest ground the sweep will colour [m above the datum].
   Exact: between two rows the vector is linear in altitude, so |v| can only turn where
   v . dv/de = 0, which is evaluated too. Every pixel therefore lies inside [lo_ms, hi_ms] and
   surfmapWindT01() never extrapolates.
   Banded rows (#767) interleave in altitude, so the walk goes per BAND and takes the union --
   exact because windAt() answers a place with the narrowest band covering it and nothing else. */
inline void windRampEnds(const std::vector<WindLevel> &rows, double elev_lo, double elev_hi,
                         double &lo_ms, double &hi_ms) {
    assert(!rows.empty() && elev_lo <= elev_hi);
    lo_ms = 1e300; hi_ms = -1e300;
    std::vector<int> idx(rows.size());
    for(size_t i = 0; i < rows.size(); i++) { idx[i] = (int)i; }
    std::sort(idx.begin(), idx.end(), [&](int a, int b) {
        const WindLevel &A = rows[a], &B = rows[b];
        if(A.lat0 != B.lat0) { return A.lat0 < B.lat0; }
        if(A.lat1 != B.lat1) { return A.lat1 < B.lat1; }
        if(A.lon0 != B.lon0) { return A.lon0 < B.lon0; }
        if(A.lon1 != B.lon1) { return A.lon1 < B.lon1; }
        return A.alt < B.alt;
    });
    auto consider = [&](const glm::dvec2 &v) {
        const double sp = glm::length(v);
        if(sp < lo_ms) { lo_ms = sp; }
        if(sp > hi_ms) { hi_ms = sp; }
    };
    // One band's own profile at one altitude: windAt()'s hold-outside / lerp-inside law.
    auto at_alt = [&](size_t s, size_t e, double alt) {
        if(alt <= rows[idx[s]].alt) {
            return glm::dvec2(rows[idx[s]].east, rows[idx[s]].north);
        }
        if(alt >= rows[idx[e - 1]].alt) {
            return glm::dvec2(rows[idx[e - 1]].east, rows[idx[e - 1]].north);
        }
        for(size_t k = s + 1; k < e; k++) {
            const double a0 = rows[idx[k - 1]].alt, a1 = rows[idx[k]].alt;
            if(alt > a0 && alt <= a1) {
                const double f = (a1 > a0) ? (alt - a0) / (a1 - a0) : 0.0;
                const glm::dvec2 v0(rows[idx[k - 1]].east, rows[idx[k - 1]].north);
                const glm::dvec2 v1(rows[idx[k]].east, rows[idx[k]].north);
                return v0 + f * (v1 - v0);
            }
        }
        assert(false);   // bracketed above, so unreachable
        return glm::dvec2(0.0);
    };
    for(size_t s = 0; s < idx.size(); ) {
        size_t e = s + 1;
        while(e < idx.size() && windSameBand(rows[idx[s]], rows[idx[e]])) { e++; }
        consider(at_alt(s, e, elev_lo));
        consider(at_alt(s, e, elev_hi));
        for(size_t k = s; k + 1 < e; k++) {
            const double a0 = rows[idx[k]].alt, a1 = rows[idx[k + 1]].alt;
            if(a1 <= elev_lo || a0 >= elev_hi) { continue; }   // this segment is out of reach
            if(a0 > elev_lo) { consider(glm::dvec2(rows[idx[k]].east, rows[idx[k]].north)); }
            const glm::dvec2 v0(rows[idx[k]].east, rows[idx[k]].north);
            const glm::dvec2 v1(rows[idx[k + 1]].east, rows[idx[k + 1]].north);
            const glm::dvec2 dv = v1 - v0;
            const double dd = glm::dot(dv, dv);
            if(dd > 0.0) {
                /* |v| is convex along a segment, so its low end is where v . dv/de = 0 -- but
                   only at an altitude the ground can actually stand at. */
                const double t = -glm::dot(v0, dv) / dd;
                if(t > 0.0 && t < 1.0) {
                    const double dip = a0 + t * (a1 - a0);
                    const double seg_lo = a0 > elev_lo ? a0 : elev_lo;
                    const double seg_hi = a1 < elev_hi ? a1 : elev_hi;
                    const double at = dip < seg_lo ? seg_lo : (dip > seg_hi ? seg_hi : dip);
                    consider(v0 + ((at - a0) / (a1 - a0)) * dv);
                }
            }
        }
        s = e;
    }
}

/* The BIOME layer (#1571), decided once per bake. The law is terragen.h:biomeFromAltitude, so
   this answers whether there is ground to class at all AND whether that ground has been walked:
   a banded world and an unattached body both refuse rather than paint an answer (#727, #1607). */
struct BiomeLayer {
    bool ok = false;
    std::string legend;      // the sentence for --surfmap-log's note=
    std::string block;       // the same refusal in three words, for the cursor row
};

inline BiomeLayer biomeLayerFor(const Surface &s, bool built) {
    BiomeLayer bl;
    if(s.bands) {
        bl.legend = "this world is banded: it has no solid ground to class into regions";
        bl.block = "banded";
    } else if(!built) {
        bl.legend = "this body's terrain has not built yet: its region cuts come from that build";
        bl.block = "not built";
    } else {
        bl.ok = true;
    }
    assert(bl.ok || (!bl.legend.empty() && !bl.block.empty()));
    return bl;
}

/* One FLAT colour per biome (#1571): the law answers a NAME, so a ramp would invent an order it
   does not have and smooth over the bucket seams, which are the whole finding. Tested distinct. */
inline void biomeColor(Biome b, unsigned char &r, unsigned char &g, unsigned char &c) {
    switch(b) {
        case Biome::Ocean:    r = 40;  g = 86;  c = 168; break;
        case Biome::Lowland:  r = 92;  g = 158; c = 84;  break;
        case Biome::Midlands: r = 198; g = 176; c = 96;  break;
        case Biome::Mountain: r = 152; g = 148; c = 152; break;
        case Biome::Desert:   r = 226; g = 150; c = 58;  break;
        case Biome::Polar:    r = 238; g = 242; c = 248; break;
        default:              r = 86;  g = 86;  c = 86;  break;  // the refused-field grey
    }
}

/* The census: what share of the picture fell in each bucket (#1571). Weighted by cos(lat) like
   every other map mean, so an equirect grid does not count its pole pixels as continents. Empty
   buckets are left out, so a world that is all ocean reads as one word. */
constexpr int kBiomeHistN = 7;   // Biome::None .. Biome::Polar, in enum order
// The bucket array is indexed straight from the enum, and the worker loop that fills it never
// sees the bound. A new biome without this line is a stack smash on a worker thread.
static_assert((int)Biome::Polar == kBiomeHistN - 1, "biome buckets follow Biome's order");
inline void biomeCensus(const double w[kBiomeHistN], double total, char *buf, int n) {
    // Whole census first: a row that runs out mid-bucket prints a share that reads as a
    // whole area, which is worse than the dash (#1607). 160 is the seven-bucket print twice over.
    char all[160];
    int off = 0;
    for(int i = 0; i < kBiomeHistN; i++) {
        if(off >= (int)sizeof all - 1 || !(w[i] > 0.0) || !(total > 0.0)) { continue; }
        const int wrote = snprintf(all + off, sizeof all - off, "%s%s=%.1f",
                                   (off > 0) ? "," : "", biomeName((Biome)i), 100.0 * w[i] / total);
        if(wrote <= 0 || wrote >= (int)(sizeof all) - off) { off = -1; break; }
        off += wrote;
    }
    if(off <= 0 || off >= n) { snprintf(buf, (size_t)n, "-"); return; }
    snprintf(buf, (size_t)n, "%s", all);
}

/* A wind (east, north) [m/s] as a pixel delta on the equirect map (#769). Row 0 is the north
   pole and column 0 is lon 0 (equirect.h), so east is +x and north is -y.
   East carries a 1/cos(lat): the projection spends the same pixels on a degree of longitude
   wherever it is, so an arrow built from the raw components tilts an east wind toward the pole.
   This fixes the ANGLE only -- the arrow's LENGTH comes from surfmapWindT01. The divide is
   floored at kMapPoleCos because inside ~85 deg the map is degenerate anyway. */
inline constexpr double kMapPoleCos = 0.08;
inline glm::dvec2 surfmapWindPixelVec(double east, double north, double cos_lat) {
    const double cl = cos_lat < kMapPoleCos ? kMapPoleCos : cos_lat;
    return glm::dvec2(east / cl, -north);
}

/* The [0,1] position of a ground speed in a body's own ramp. lo == hi spans nothing, so the
   picture takes the midpoint: one honest flat colour, not a gradient the eye invents. */
inline double surfmapWindT01(double speed_ms, double lo_ms, double hi_ms) {
    return (hi_ms > lo_ms) ? (speed_ms - lo_ms) / (hi_ms - lo_ms) : 0.5;
}

/* WHICH pixel rows get a row of wind arrows (#780): a uniform grid for a whole-sphere table,
   rings at each band's centre latitude when the table has real LATITUDE structure. Two bounds
   pull opposite ways and the grid is the fallback for both: ringing needs at least
   kMinArrowRings rows DRAWN (not bands found -- centres can round to one row), and rings must
   sit `need` px apart, the arrow's vertical footprint decided from the table's most meridional
   ROW so a coarse bake cannot fool it. A pole row is never drawn by either set. */
inline constexpr size_t kMinArrowRings = 10;

struct ArrowRowPlan {
    std::vector<int> grid;      // the uniform rows, ascending
    std::vector<int> rings;     // one row per band centre, ascending; empty if ringing lost
    bool from_bands = false;    // which of the two the caller must draw
    int bands = 0;              // distinct (lat0, lat1) pairs in the table
};

inline ArrowRowPlan surfmapArrowRows(const std::vector<WindLevel> &rows, int h, int stride,
                                     double half, double head) {
    assert(!rows.empty() && stride >= 1 && h >= 2);
    assert(half > 0.0 && head > 0.0);
    ArrowRowPlan plan;
    for(int j = stride / 2; j < h; j += stride) {
        if(j == 0 || j == h - 1) { continue; }   // a pole, reached by an odd bake size
        plan.grid.push_back(j);
    }

    std::vector<std::pair<double, double>> bands;
    bands.reserve(rows.size());
    for(const WindLevel &r : rows) { bands.push_back({r.lat0, r.lat1}); }
    std::sort(bands.begin(), bands.end());
    bands.erase(std::unique(bands.begin(), bands.end()), bands.end());
    plan.bands = (int)bands.size();
    if(bands.size() < kMinArrowRings) { return plan; }

    double merid = 0.0;   // most meridional row in the table, as a fraction of itself
    for(const WindLevel &r : rows) {
        const double sp = std::hypot(r.east, r.north);
        if(sp > 0.0) { merid = std::max(merid, std::fabs(r.north) / sp); }
    }
    const int need = (int)std::ceil(2.0 * merid * half + head + 1.0);

    for(const auto &b : bands) {
        // equirectDirAt inverts to j = (90 - lat) / 180 * (h - 1); a band centre is in range.
        const int j = (int)std::llround((90.0 - 0.5 * (b.first + b.second))
                                        / 180.0 * (double)(h - 1));
        assert(j >= 0 && j <= h - 1);
        if(j == 0 || j == h - 1) { continue; }   // a pole: one degenerate arrow, all the way along
        plan.rings.push_back(j);
    }
    /* Into pixel order, which runs the OTHER way from latitude: the band list sorts south to
       north while row 0 is the north pole. Unique BEFORE the spacing and minimum are asked, so a
       duplicate cannot fail the spacing check for the wrong reason. */
    std::sort(plan.rings.begin(), plan.rings.end());
    plan.rings.erase(std::unique(plan.rings.begin(), plan.rings.end()), plan.rings.end());
    if(plan.rings.size() < kMinArrowRings) { plan.rings.clear(); return plan; }
    for(size_t k = 1; k < plan.rings.size(); k++) {
        if(plan.rings[k] - plan.rings[k - 1] < need) { plan.rings.clear(); return plan; }
    }
    plan.from_bands = true;
    return plan;
}

/* #1319: the Surface Map's LABEL declutter. A label claims the rect it draws into and a name
   that cannot find clean ground is dropped -- the GLYPHS all still draw, so no site disappears,
   only the shouting. Two rules keep the drops to the necessary ones: a name prefers the glyph's
   RIGHT and only moves left when that is taken or off-picture, and names are claimed in REVERSE
   draw order, because glyphs paint in draw order so the LAST one wins the pixels. Draw order is
   TerrainBody::pads' authored order, so nothing flickers while the map sits still. */
struct SurfLabelRect { float x0, y0, x1, y1; };

inline bool surfLabelClash(const SurfLabelRect &a, const SurfLabelRect &b) {
    return a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
}

struct SurfLabelBoard {
    // True when this label drew, false when a name already owns the ground it would write on.
    bool claim(const SurfLabelRect &r) {
        for(const SurfLabelRect &c : claimed) {
            if(surfLabelClash(c, r)) { return false; }
        }
        claimed.push_back(r);
        return true;
    }
    /* Where a name may go, in the order it tries them, and `took` says which it got: right-fit,
       left-fit, then either side that at least OVERLAPS, else hidden. A fit-only rule is too
       strict -- labels that hang just over the border read fine. min_x/max_x are the window's
       viewport, not the baked image: at zoom > 1 the image is wider than the player can see. */
    bool place(const SurfLabelRect &right, const SurfLabelRect &left,
               float min_x, float max_x, SurfLabelRect &took) {
        const SurfLabelRect *order[4] = {
            (right.x0 >= min_x && right.x1 <= max_x) ? &right : nullptr,
            (left.x0 >= min_x && left.x1 <= max_x) ? &left : nullptr,
            (right.x0 < max_x && right.x1 > min_x) ? &right : nullptr,
            (left.x0 < max_x && left.x1 > min_x) ? &left : nullptr,
        };
        for(const SurfLabelRect *r : order) {
            if(r != nullptr && claim(*r)) { took = *r; return true; }
        }
        return false;
    }
    std::vector<SurfLabelRect> claimed;
};

struct Game;
struct TerrainBody;   // surfmapTargetBody()'s answer; the caller owns it
/* Whose map the window draws and whose map a bake paints: ONE answer, because the
   window re-asks every frame until the picture it wants exists, and a compute that
   refused for a different reason would be asked forever (#1640). Null = nothing to map. */
TerrainBody *surfmapTargetBody(const Game &g);

// Request the surface map: snapshot inputs on the main thread, post the
// sweep to the background worker (g.jobs).
void surfmapCompute(Game &g);

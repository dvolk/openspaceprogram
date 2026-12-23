// gameui_atlas.cpp -- the Research Lab, the world Atlas and their dump rows.
// Split out of gameui.cpp (#1464): dossiers of every body, station and ground site,
// built once per science change (#87) rather than per frame.

#include "gameui.h"

#include <algorithm>
#include <cassert>
#include <cstdarg>   // va_list for fmtRow
#include <cmath>
#include <compare>
#include <cstdio>
#include <format>
#include <map>
#include <numbers>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "game.h"         // g.* everywhere: gameui.h only names Game, so this TU asks.
#include "atmo.h"         // AtmosphereParams: the dossier's air rows and atlasMix
#include "authored.h"     // surface.authoredPeak: the terrain rows the atlas prints
#include "buildingorbit.h" // the frame mode a station's dossier names
#include "buildings.h"    // the atlas's ground-site rows: stripWind, isRunway (#1294)
#include "calendar.h"     // CalTime
#include "constants.h"    // kSurfaceModeAlt (the HUD's surface/orbital flip), map zoom bounds
#include "drag.h"         // airTemperature/airPressure/airSoundSpeed (the air rows)
#include "equirect.h"     // equirectLonLat / equirectDir
#include "angmath.h"      // acosUnit: the one acos(clamp) spelling (#622)
#include "fmt.h"          // fmt_dist / fmt_time
#include "frame.h"        // Frame: a station's orbit row
#include "gameui_share.h" // siteKindTag / windToward / kStationRgba, one spelling shared
                          // with the flight readouts (#1464)
#include "groundtemp.h"   // groundTemperature/groundAnchor_K: the dossier's ground-swing
                          // row (#724 rung C), the same law utils/ground_model.py authored
                          // f with.
#include "orbit.h"        // OrbitElements in the station dossiers
#include "science.h"      // labEntries: which dossiers the Lab has unlocked
#include "scene.h"        // SceneId, SceneFrame, Backdrop
#include "solar.h"        // solarFlux/blackbodyTemperature (the atlas' starlight rows,
                          // #687). The same helpers --solar-log bills parts with, so the
                          // dossier and the log cannot drift into two versions of one law.
#include "system.h"       // list_systems
#include "terragen.h"     // the surface rows the dossiers read
#include "terrain.h"      // TerrainBody / StaticBuilding: what an AtlasFact describes
#include "uiwins.h"       // drawWin / the window ids
#include "vehicle.h"      // dragAtm: the same AtmosphereParams -> DragAtmosphere seam the
                          // flight model uses, so the atlas cannot drift from it.

#include "../middleware/imgui/imgui.h"

// GLM's gtx extensions (glm::angle in the station rows) hard-error without this.
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/vector_angle.hpp>

// Rows are PRE-BUILT, not rebuilt per frame (#87): researchLabEnter fills g.labRows;
// the render self-heals if g.science.version has moved on.

static void buildAtlasRows(Game &g);

void researchLabEnter(Game &g) {
    const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
    g.labRows = labEntries(g.science.recovered, cal);
    g.labRowsVersion = g.science.version;
    buildAtlasRows(g);
}

void drawResearchLab(Game &g) {
    drawWin(g, W_ResearchLab, [&] {
        // Esc does the same (labKeyActions).
        if(ImGui::Button("Back to Space Center")) {
            popScene(g);
        }
        // The X alone would leave no way to reopen the atlas.
        bool atlas_on = winOpen(W_ResearchAtlas);
        if(ImGui::Checkbox("System Atlas", &atlas_on)) {
            setWinOpen(W_ResearchAtlas, atlas_on);
        }
        ImGui::Separator();
        ImGui::Text("Science: %d", g.science.score);
        ImGui::Separator();
        if(g.science.recovered.empty()) {
            ImGui::TextDisabled("No recovered experiment data yet.");
            ImGui::TextDisabled(
                "Run experiments aboard a crewed ship and recover it to "
                "archive them here.");
        } else {
            // Self-heal: the career log moved since the rows were built.
            if(g.labRowsVersion != g.science.version) {
                const Calendar &cal =
                    g.sys.home ? g.sys.home->cal : Calendar{};
                g.labRows = labEntries(g.science.recovered, cal);
                g.labRowsVersion = g.science.version;
            }
            // The archive outgrows the window, so the child scrolls.
            ImGui::BeginChild("##recovered", ImVec2(0.0f, 0.0f));
            for(const LabEntry &r : g.labRows) {
                ImGui::TextUnformatted(r.line1.c_str());
                if(!r.line2.empty()) {
                    ImGui::TextDisabled("%s", r.line2.c_str());
                }
            }
            ImGui::EndChild();
        }
    });
}

namespace {
// imgui clips a Selectable's text with no ellipsis; this indent is the only
// accommodation for long names in the narrow list column.
constexpr int kAtlasIndent = 2;

// A (family, situation) study-slot: the identity key for the coverage count.
// (Not "Slot": ui::Slot is a different thing in scope.)
struct AtlasSlot {
    std::string type;
    int situation = 0;
    bool operator<(const AtlasSlot &o) const {
        if(type != o.type) { return type < o.type; }
        return situation < o.situation;
    }
};

size_t atlasTotalSlots() {
    size_t total = 0;
    for(const ExperimentDef &d : experimentDefs()) {
        total += (size_t)d.valid_in.size();
    }
    return (total > 0) ? total : 1;   // a missing table must not divide by 0
}

/* Shares normalized to sum 100; stable_sort keeps the authored order, which the
   dossier claims is information (#630). */
static std::vector<MixFraction> atlasMix(const AtmosphereParams &a) {
    std::vector<MixFraction> m = a.composition;
    if(m.empty()) {
        int k = 0;
        const MixFraction *air = dryAirMix(k);
        m.assign(air, air + k);
    }
    double total = 0.0;
    for(const MixFraction &x : m) { total += x.fraction; }
    assert(total > 0.0);
    for(MixFraction &x : m) { x.fraction /= total; }
    std::stable_sort(m.begin(), m.end(),
                     [](const MixFraction &p, const MixFraction &q) {
        return p.fraction > q.fraction;
    });
    return m;
}

/* vsnprintf plus what it lacks: the wanted length. e2e regex-pins these rows, so
   truncation must crash loudly, not slip through. */
static int fmtRow(char *buf, size_t n, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int want = std::vsnprintf(buf, n, fmt, ap);
    va_end(ap);
    assert(want >= 0 && want < static_cast<int>(n));
    return want;
}


/* The system JSON read back in friendly units: a row disagreeing with what the game
   flies means the DERIVATION is wrong, not this text. */
void atlasDossier(const TerrainBody &b, std::vector<AtlasFact> &f) {
    // v[128]: system.cpp's 110-char provenance cap plus headroom.
    char v[128], w[64];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    auto head = [&](const char *title) {
        f.push_back(AtlasFact{ title, std::string(), true });
    };

    head("body");
    // A switch, not a ternary chain: the compiler notices a new BodyType.
    auto type_word = [](const TerrainBody &b) {
        switch(b.type) {
        case BodyType::Star:        return "star";
        case BodyType::Moon:        return "moon";
        case BodyType::Asteroid:    return "asteroid";
        case BodyType::DwarfPlanet: return "dwarf planet";
        case BodyType::Comet:       return "comet";
        case BodyType::Planet:      return "planet";
        }
        assert(!"atlas dossier: a BodyType with no word");
        return "planet";    // only reachable if asserts are compiled out
    };
    line("type", type_word(b));
    line("radius", fmt_dist((double)b.radius, v, sizeof v));
    line("mass", fmt_mass((double)b.mass, v, sizeof v));
    line("surface gravity", fmt_accel(b.g, v, sizeof v));
    line("escape velocity",
         fmt_speed(std::sqrt(2.0 * b.mu / (double)b.radius), v, sizeof v));
    line("surface orbit",
         fmt_speed(std::sqrt(b.mu / (double)b.radius), v, sizeof v));
    // The MEASURED solar day, not the civil 86400 s day (#201).
    line("day length", b.cal.solar_day_seconds > 0.0
                         ? fmt_time(b.cal.solar_day_seconds, v, sizeof v)
                         : "none (no spin)");
    if(b.rot_frame != nullptr) {
        // The pole is the spin frame's +Y; initial_orient carries the authored tilt.
        line("axial tilt", fmt_deg(acosUnit(b.rot_frame->initial_orient[1].y), v, sizeof v));
        line("surface shell", fmt_dist(b.rot_frame->soi, v, sizeof v));
    }
    if(b.frame != nullptr) {
        // A star has no parent, so its frame carries the universe bound, not an SoI.
        line(b.frame->parent == nullptr ? "universe bound" : "SoI",
             fmt_dist(b.frame->soi, v, sizeof v));
    }

    head("surface");
    if(b.isStar()) { line("ground", "none (a star)"); }
    else if(b.surface.bands) { line("ground", "none (gas giant)"); }
    else { line("ground", "solid"); }
    if(!b.isStar() && !b.surface.bands) {
        if(b.surface.has_sea) {
            fmtRow(v, sizeof v, "yes, %+.0f m, %s sea",
                     (double)b.surface.sea_level,
                     oceanModeName(b.surface.ocean_mode));
            line("seas", v);
            /* The surface the loader actually BUILT, not the authored mode. Mesh
               mode draws this exact radius, so the row is the coast's datum (#1585). */
            if(b.ocean != nullptr) {
                line("sea surface", fmt_dist((double)b.ocean_radius,
                                             v, sizeof v));
            }
        } else { line("seas", "none"); }
        /* authoredPeak(), not `amplitude`: a mapped body never multiplies the map by
           amplitude, so the raw field overstates relief. */
        line("relief", fmt_dist((double)b.surface.authoredPeak(), v, sizeof v));
        if(b.ready) {
            // Measured by the heavy pass over the built heightfield.
            line("highest ground",
                 fmt_dist((double)b.surface.max_height, v, sizeof v));
        }
    }
    const AtmosphereParams &at = b.surface.atmosphere;
    if(at.enabled) {
        line("atmosphere top", fmt_dist(at.top(), v, sizeof v));
        if(!at.layers.empty()) {
            // A layer table REPLACES the exponential: no one scale height to quote.
            fmtRow(v, sizeof v, "%d levels to %s", (int)at.layers.size(),
                     fmt_dist(at.layers.back().base_alt, w, sizeof w));
            line("air profile", v);
        } else if(at.scale_height > 0.0) {
            line("scale height", fmt_dist(at.scale_height, v, sizeof v));
        }
        // sea_level_density can be 0: the drawn rim exists independently of drag air.
        if(at.sea_level_density > 0.0) {
            fmtRow(v, sizeof v, "%.3f kg/m3", at.sea_level_density);
            line("air density", v);
            /* One exponential is isothermal: T, p and sound speed follow from H and
               g; layered bodies read them at the datum instead. Tests pin Kelvin. */
            const DragAtmosphere da = dragAtm(at, b);
            const double airK = airTemperature(da, 0.0);
            fmtRow(v, sizeof v, "%.1f K (%.1f C)", airK, celsiusOf(airK));
            line(at.layers.empty() ? "air temp (isothermal)" : "air temp (sea level)", v);
            fmtRow(v, sizeof v, "%.1f kPa", airPressure(da, 0.0) / 1000.0);
            line("air pressure", v);
            fmtRow(v, sizeof v, "%.1f m/s", airSoundSpeed(da, 0.0));
            line("sound speed", v);
            // air_follow: how far the near-ground air is pulled toward the ground
            // profile.
            if(followAuthored(at.air_follow)) {
                fmtRow(v, sizeof v, "%.3f", at.air_follow);
                line("air coupling", v);
            } else {
                line("air coupling", "-");
            }
            // One row per gas, biggest first; a gas authored at zero is skipped.
            {
                const std::vector<MixFraction> mix = atlasMix(at);
                char lab[32];
                for(const MixFraction &x : mix) {
                    assert(x.gas != nullptr);   // the loader names every gas it accepts
                    if(!(x.fraction > 0.0)) { continue; }
                    snprintf(lab, sizeof lab, "air gas %s", x.gas->name);
                    fmtRow(v, sizeof v, "%.4g%%", 100.0 * x.fraction);
                    line(lab, v);
                }
            }
            /* "by mass" because the gas rows above are by MOLE; %.4g so a trace
               oxidizer does not read as 0.0%. */
            if(at.oxidizer_share > 0.0) {
                fmtRow(v, sizeof v, "%.4g%% by mass", 100.0 * at.oxidizer_share);
            } else {
                fmtRow(v, sizeof v, "none");
            }
            line("air oxidizer", v);
            /* One row per authored level, ground-relative (airspeed lives on the
               Surface window); generated fields announce their provenance. */
            const bool gen_wind = !at.wind_gen_law.empty();
            if(gen_wind) {
                char gv[176];
                // Belts per hemisphere; asked and granted can differ (64-row cap).
                const int belts = (at.wind_gen_bands - 1) / 2;
                if(!std::isfinite(at.wind_gen_ro)) {
                    snprintf(gv, sizeof gv, "%s: no spin, so no belts -- the column"
                                            " is the wind", at.wind_gen_law.c_str());
                } else if(belts <= 0) {
                    snprintf(gv, sizeof gv, "%s: Ro %.3g, no belts -- rotation never"
                                            " constrains this flow",
                             at.wind_gen_law.c_str(), at.wind_gen_ro);
                } else if(at.wind_gen_asked > belts) {
                    snprintf(gv, sizeof gv, "%s: Ro %.3g, %d %s per hemisphere -- the"
                                            " 64-row budget kept %d of %d asked (Rhines"
                                            " scale %.3g deg)",
                             at.wind_gen_law.c_str(), at.wind_gen_ro, belts,
                             belts == 1 ? "belt" : "belts", belts, at.wind_gen_asked,
                             at.wind_gen_jet_deg);
                } else {
                    snprintf(gv, sizeof gv, "%s: Ro %.3g, %d %s per hemisphere,"
                                            " Rhines scale %.3g deg",
                             at.wind_gen_law.c_str(), at.wind_gen_ro, belts,
                             belts == 1 ? "belt" : "belts", at.wind_gen_jet_deg);
                }
                line("air wind (generated)", gv);
            }
            /* Generated tables print the equatorial belt only (strongest) and count
               the rest; authored tables print every row. */
            int hidden_rows = 0;
            for(const WindLevel &wl : at.wind) {
                if(gen_wind && !(wl.lat0 <= 0.0 && wl.lat1 > 0.0)) { ++hidden_rows; continue; }
                char lab[96];
                const bool all_lat = (wl.lat0 == -90.0 && wl.lat1 == 90.0);
                const bool all_lon = (windRowSpanDeg(wl) >= 360.0);
                // Antimeridian bands store start+width internally; echo the authored
                // number, not the internal one.
                const double lon_end = std::fmod(wl.lon1, 360.0);
                if(all_lat && all_lon) {
                    snprintf(lab, sizeof lab, "air wind %s",
                             fmt_dist(wl.alt, w, sizeof w));
                } else if(all_lat) {
                    snprintf(lab, sizeof lab, "air wind %s, lon %.0f/%.0f",
                             fmt_dist(wl.alt, w, sizeof w), wl.lon0, lon_end);
                } else if(all_lon) {
                    snprintf(lab, sizeof lab, "air wind %s, lat %+.0f/%+.0f",
                             fmt_dist(wl.alt, w, sizeof w), wl.lat0, wl.lat1);
                } else {
                    snprintf(lab, sizeof lab,
                             "air wind %s, lat %+.0f/%+.0f, lon %.0f/%.0f",
                             fmt_dist(wl.alt, w, sizeof w), wl.lat0, wl.lat1,
                             wl.lon0, lon_end);
                }
                if(wl.up != 0.0) {
                    fmtRow(v, sizeof v, "%.4g m/s %s, up %.3g m/s",
                           std::hypot(wl.east, wl.north),
                           windToward(wl.east, wl.north), wl.up);
                } else {
                    fmtRow(v, sizeof v, "%.4g m/s %s", std::hypot(wl.east, wl.north),
                           windToward(wl.east, wl.north));
                }
                line(lab, v);
            }
            if(gen_wind && hidden_rows > 0) {
                char hv[96];
                snprintf(hv, sizeof hv, "%d more rows (one per anchor per belt) not"
                                        " listed -- the wind map shows them all",
                         hidden_rows);
                line("air wind", hv);
            }
        } else {
            line("air density", "none (rim only)");
        }
    } else { line("atmosphere", "none"); }
    if(b.surface.clouds.enabled) {
        // Clouds bake into the Surface Map's ground albedo but NOT the bond-albedo
        // row; this row exposes that.
        fmtRow(v, sizeof v, "%s, %.0f%% cover",
                 fmt_dist((double)b.surface.clouds.height, w, sizeof w),
                 100.0 * (double)b.surface.clouds.coverage);
        line("cloud deck", v);
    }
    for(const RingParams &r : b.surface.rings) {
        line(r.name.empty() ? "ring band" : r.name.c_str(),
             (std::string(fmt_dist(r.inner, v, sizeof v)) + " - "
              + fmt_dist(r.outer, w, sizeof w)).c_str());
    }

    /* The distance is the MEAN orbit of the nearest ancestor that orbits the star
       (a moon reads its planet's orbit). Absent values DASH: 0.0 is a real reading
       elsewhere (#727). */
    head("starlight");
    const TerrainBody *sun = nullptr;
    const Frame *link = nullptr;
    for(const Frame *f = b.frame; f != nullptr; f = f->parent) {
        if(f->parent == nullptr || f->parent->body == nullptr) { break; }
        if(f->parent->body->isStar()) { sun = f->parent->body; link = f; break; }
    }
    if(b.isStar()) {
        // A star's authored T is its PHOTOSPHERE, not a ground temperature; a star
        // IS the black body, so there is no black-body row.
        if(thermalAuthored(b.surface.temperature)) {
            fmtRow(v, sizeof v, "%.1f K", b.surface.temperature);
        } else { fmtRow(v, sizeof v, "-"); }
        line("surface temp (photosphere)", v);
        if(b.star_luminosity > 0.0) {
            fmtRow(v, sizeof v, "%.4g W", b.star_luminosity);
        } else { fmtRow(v, sizeof v, "-"); }
        line("luminosity", v);
    } else {
        double a_sun = 0.0;
        if(link != nullptr && link->orb_ang_speed > 0.0 && link->parent_mu > 0.0) {
            a_sun = std::cbrt(link->parent_mu
                              / (link->orb_ang_speed * link->orb_ang_speed));
        }
        const double flux = (sun != nullptr) ? solarFlux(sun->star_luminosity, a_sun) : 0.0;
        if(flux > 0.0) { fmtRow(v, sizeof v, "%.4g W/m2", flux); }
        else { fmtRow(v, sizeof v, "-"); }
        line(link != nullptr && link != b.frame ? "sunlight (parent's orbit)"
                                                : "sunlight (mean orbit)", v);
        const bool albedo = albedoAuthored(b.surface.bond_albedo);
        if(albedo) {
            // Provenance rides in albedo_src and prints in --solar-log, not here (#759).
            fmtRow(v, sizeof v, "%.3f", b.surface.bond_albedo);
            line("bond albedo", v);
        } else { line("bond albedo", "-"); }
        /* derivedBlackbody_K answers 0.0 for "cannot be derived" -- the dash below
           IS the guard. */
        const double bb = derivedBlackbody_K(flux, b.surface.bond_albedo);
        if(bb > 0.0) {
            fmtRow(v, sizeof v, "%.1f K", bb);
            line("black-body temp", v);
        } else { line("black-body temp", "-"); }
        /* A banded giant's authored row is "temperature at 1 bar", so its gap is
           arithmetic, not a "greenhouse" claim (#738). */
        const bool giant = b.surface.bands;
        if(thermalAuthored(b.surface.temperature)) {
            fmtRow(v, sizeof v, "%.1f K (%.1f C)", b.surface.temperature,
                     celsiusOf(b.surface.temperature));
            line(giant ? "temp at 1 bar" : "surface temp", v);
            if(bb > 0.0) {
                fmtRow(v, sizeof v, "%+.1f K", b.surface.temperature - bb);
                line(giant ? "level - airless mean" : "greenhouse gap", v);
            } else { line(giant ? "level - airless mean" : "greenhouse gap", "-"); }
        } else {
            line(giant ? "temp at 1 bar" : "surface temp", "-");
            line(giant ? "level - airless mean" : "greenhouse gap", "-");
        }
        /* The swing prints the two ends the even_share knob forces; no authored swing
           dashes -- silence does not mean night equals day (#726/#727). */
        const double airT = airDatum_K(b.surface.atmosphere);
        const GroundAnchorRung anchorRung = groundAnchorRung(b.surface.temperature, airT, bb);
        const double anchor = groundAnchor_K(b.surface.temperature, airT, bb);
        if(anchor > 0.0 && evenShareAuthored(b.surface.even_share)) {
            const double f = b.surface.even_share;
            fmtRow(v, sizeof v, "%.1f to %.1f K",
                     groundTemperature(anchor, f, 0.0),
                     groundTemperature(anchor, f, 1.0));
            line(giant ? "level swing" : "ground swing", v);
            /* #830: the lag knob -- a lagged world never paints its hot end at the
               swing's law ends; absence dashes, a stated 0.0 prints (#727). */
            if(lagTauAuthored(b.surface.lag_tau)) {
                const double sd = b.cal.solar_day_seconds;
                char dv[32];
                if(sd > 0.0) {
                    /* atan(tau) is an UPPER bound on the map's lag, hence "up to". The
                       day is the MEASURED solar day, never the sidereal period. */
                    const double phase_deg = glm::degrees(std::atan(b.surface.lag_tau));
                    fmtRow(v, sizeof v, "%.4f rad of phase (hottest ground up to %.1f deg / %.2f h past noon; day %s)",
                             b.surface.lag_tau, phase_deg,
                             phase_deg / 360.0 * sd / 3600.0,
                             fmt_time(sd, dv, sizeof dv));
                } else {
                    fmtRow(v, sizeof v, "%.4f rad of phase (no day to convert against)",
                             b.surface.lag_tau);
                }
                line(giant ? "level lag" : "ground lag", v);
            } else {
                line(giant ? "level lag" : "ground lag", "-");
            }
            /* #836: what the lag LEAVES of the swing, priced at one latitude (equator
               at equinox, sea level); present only where a lag is active. The forcing
               pair defaults to the law's ends, then the sampled pair below. */
            double worn_ylo = 0.0, worn_yhi = 1.0;
            if(lagTauActive(b.surface.lag_tau)) {
                assert(!giant);   // the loader refuses a lag on a banded world (system.cpp)
                const GroundLagRow row = groundLagRow(0.0, 0.0, b.surface.lag_tau);
                double ylo = 1e300, yhi = -1e300;
                for(int k = 0; k < 720; k++) {
                    const double y = row.at(2.0 * std::numbers::pi * k / 720.0);
                    if(y < ylo) { ylo = y; }
                    if(y > yhi) { yhi = y; }
                }
                // A unit-mass filter of a forcing within [0,1] stays within it.
                assert(ylo >= 0.0 && yhi <= 1.0 + 1e-9);
                fmtRow(v, sizeof v,
                         "%.1f to %.1f K (equinox at sea level; what the lag leaves of the "
                         "swing above)",
                         groundTemperature(anchor, f, ylo),
                         groundTemperature(anchor, f, yhi));
                line("ground at equator", v);
                worn_ylo = ylo;
                worn_yhi = yhi;
            }
            /* #793: where relief is live the anchor is the sea-level DATUM; the label
               says so only there. */
            const bool relief_here = b.surface.reliefOn();
            /* #801: a computed anchor carries groundAnchorSource's own words; a stated
               one with nothing to add stays bare. */
            const std::string anchorSrc
                = (anchorRung == kAnchorDerived || !b.surface.temperature_src.empty())
                      ? groundAnchorSource(anchorRung, b.surface.temperature_src)
                      : std::string();
            if(anchorSrc.empty()) {
                fmtRow(v, sizeof v, "%.1f K", anchor);
            } else {
                fmtRow(v, sizeof v, "%.1f K  (%s)", anchor, anchorSrc.c_str());
            }
            line(giant ? "level anchor"
                       : (relief_here ? "ground anchor (sea level)" : "ground anchor"), v);
            /* The same law at authoredPeak(): max_height is a 1.05x shell bound no
               point reaches (terrain.h). */
            if(relief_here) {
                const double peak = (double)b.surface.authoredPeak();
                const double off = b.surface.relief_K(peak);
                const bool lagged = lagTauActive(b.surface.lag_tau);
                char hv[32];
                /* #840: a lagged summit takes the worn pair shifted by the height term;
                   it names the epoch, not the latitude (#835). */
                fmtRow(v, sizeof v,
                         lagged ? "%.1f to %.1f K at %s (equinox, after its lag)"
                                : "%.1f to %.1f K at %s",
                         groundTemperature(anchor, f, worn_ylo) + off,
                         groundTemperature(anchor, f, worn_yhi) + off,
                         fmt_dist(peak, hv, sizeof hv));
                line("ground at peak", v);
            }
        } else {
            line(giant ? "level swing" : "ground swing", "-");
        }
    }

    head("orbit");
    const Frame *fr = b.frame;
    if(fr == nullptr) { return; }
    if(fr->parent == nullptr || fr->parent->body == nullptr) {
        line("about", "nothing (the star)");
        return;
    }
    const TerrainBody *par = fr->parent->body;
    line("about", par->name.c_str());
    if(fr->orb_ang_speed <= 0.0 || fr->parent_mu <= 0.0) {
        line("orbit", "fixed offset (not orbiting)");
        return;
    }
    const double n = fr->orb_ang_speed;
    const double a = std::cbrt(fr->parent_mu / (n * n));
    line("semi-major axis", fmt_dist(a, v, sizeof v));
    // p = h^2/mu = a(1-e^2), read off the epoch rail state.
    const double h = glm::length(glm::cross(fr->orbit_pos0, fr->orbit_vel0));
    const double e = std::sqrt(std::max(0.0, 1.0 - (h * h / fr->parent_mu) / a));
    fmtRow(v, sizeof v, "%.4f", e);
    line("eccentricity", v);
    // Alt rows are above mean sea level, matching ORBITAL's PeA/ApA (#405).
    const double surf = par->seaLevelRadius();
    line("periapsis", fmt_dist(a * (1.0 - e), v, sizeof v));
    line("periapsis alt", fmt_dist(a * (1.0 - e) - surf, v, sizeof v));
    if(e < 1.0) {
        line("apoapsis", fmt_dist(a * (1.0 + e), v, sizeof v));
        line("apoapsis alt", fmt_dist(a * (1.0 + e) - surf, v, sizeof v));
    }
    line("period", fmt_time(2.0 * std::numbers::pi / n, v, sizeof v));
    /* Plane tilt in three references: the system plane, the parent plane "incl_ref"
       authors against, and the parent's equator -- they differ for a moon of an
       inclined planet. */
    const glm::dvec3 nrm = fr->orient * glm::dvec3(0.0, 1.0, 0.0);
    const double tilt_parent = acosUnit(fr->orient[1].y);
    // root_orient carries the whole parent chain, and rails never spin their own
    // frame, so this normal is constant in time.
    const glm::dvec3 nrm_root =
        glm::normalize(fr->root_orient * glm::dvec3(0.0, 1.0, 0.0));
    const double tilt_ecl = acosUnit(nrm_root.y);
    line("plane tilt (ecl)", fmt_deg(tilt_ecl, v, sizeof v));
    if(std::fabs(tilt_parent - tilt_ecl) > 1e-4) {
        line("plane tilt (parent)", fmt_deg(tilt_parent, v, sizeof v));
    }
    if(par->rot_frame != nullptr) {
        const glm::dvec3 paxis = glm::normalize(
            par->rot_frame->initial_orient * glm::dvec3(0.0, 1.0, 0.0));
        const double tilt_eq = acosUnit(glm::dot(paxis, nrm));
        if(std::fabs(tilt_eq - tilt_ecl) > 1e-4) {
            line("plane tilt (eq.)", fmt_deg(tilt_eq, v, sizeof v));
        }
    }
    /* Node and periapsis longitude in the SYSTEM plane; dashed when undefined (an
       orbit in the plane has no node, a near-circular one no periapsis direction).
       The authored node is in the PARENT's plane, listed when it differs. */
    const PlaneAngles pa = orbitPlaneAngles(
        computeOrbitElements(fr->root_orient * fr->orbit_pos0,
                             fr->root_orient * fr->orbit_vel0,
                             fr->parent_mu),
        RefPlane{});
    line("node (ecl)", pa.node_ok ? fmt_deg(pa.lan, v, sizeof v) : "-");
    const PlaneAngles pp = orbitPlaneAngles(
        computeOrbitElements(fr->orient * fr->orbit_pos0,
                             fr->orient * fr->orbit_vel0,
                             fr->parent_mu),
        RefPlane{});   // parent axes: +Y is the parent's rail-plane normal
    const double lan_gap = pa.node_ok && pp.node_ok
        ? std::fabs(std::remainder(pa.lan - pp.lan, 2.0 * std::numbers::pi)) : 1.0;
    if(pp.node_ok && lan_gap > 1e-4) {
        line("node (parent)", fmt_deg(pp.lan, v, sizeof v));
    }
    line("periapsis lon (ecl)", pa.lpe_ok ? fmt_deg(pa.lpe, v, sizeof v) : "-");
}

/* The station's authoring read back (#886): epochPos/epochVel are what placement
   built and what tickPose propagates, so a mismatch with the flight readout means
   placement or pose is wrong, not this text. */
void stationDossier(const StaticBuilding &b, const TerrainBody &host,
                    std::vector<AtlasFact> &f) {
    char v[128];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    // No section header: the --atlas-dump row already opens the block with "station".
    line("about", host.name.c_str());
    if(b.orbital) {
        const OrbitElements o = computeOrbitElements(b.epochPos, b.epochVel,
                                                     b.orbMu);
        const double sea = host.seaLevelRadius();
        line("periapsis alt", fmt_dist(periapsisAsl(o, sea), v, sizeof v));
        if(o.traj == TrajectoryClass::Elliptic) {
            line("apoapsis alt", fmt_dist(apoapsisAsl(o, sea), v, sizeof v));
            line("period", fmt_time(o.period, v, sizeof v));
        }
        // The host's inertial frame's +Y is its pole, so this reads back inc_deg.
        line("plane tilt (eq.)", fmt_deg(acosUnit(o.h_hat.y), v, sizeof v));
        line("attitude", b.attMode == buildingorbit::Mode::BodyFixed
                           ? "body-fixed (nadir)" : "sky-fixed");
        if(b.spinRate != 0.0) {
            line("spin period", fmt_time(std::numbers::pi * 2.0 / std::fabs(b.spinRate),
                                         v, sizeof v));
        }
    } else {
        /* A balloon platform: no conic, and the air branch never sets attMode -- the
           deck rides the ENU basis (buildingair.h). */
        line("altitude", fmt_dist(b.airR - host.seaLevelRadius(), v, sizeof v));
        line("latitude", fmt_deg(b.airLat, v, sizeof v));
        line("rides wind", fmt_speed(b.airEast, v, sizeof v));
        line("deck heading", fmt_deg(b.airHeading, v, sizeof v));
    }
    // The SoI bubble a ship comes to rest inside (#850).
    line("bubble", b.frame != nullptr ? fmt_dist(b.frame->soi, v, sizeof v) : "-");
    if(b.hasFlag("VAB_LAUNCH_PAD")) { line("launch pad", "yes"); }
}

/* The strip's bearing is the DERIVED one (buildings.h:stripWind), not the authored
   heading_deg -- that field is a spin about local up, not a compass reading (#1247).
   Absences dash rather than print 0.0 (#1294). */
void siteDossier(const StaticBuilding &b, const TerrainBody &host,
                 std::vector<AtlasFact> &f) {
    char v[128];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    line("about", host.name.c_str());
    /* The site carries its up direction, not a lat/lon (terrain.h); the row inverts
       it through the same equirect law the Surface Map bakes with. */
    double lon = 0.0, la = 0.0;
    equirectLonLatDeg(b.dir, lon, la);
    snprintf(v, sizeof v, "%.2f deg", la);
    line("latitude", v);
    snprintf(v, sizeof v, "%.2f deg", lon);
    line("longitude", v);
    line("above terrain", fmt_dist(b.height_m, v, sizeof v));
    if(b.hasFlag("VAB_LAUNCH_PAD")) { line("launch pad", "yes"); }
    if(!b.isRunway()) { return; }   // a pad is a point: no deck, so nothing lies across it
    line("deck length", fmt_dist(b.length_m, v, sizeof v));
    const StripWind sw = stripWind(b);
    if(sw.strip) { snprintf(v, sizeof v, "%.1f deg", sw.bearing_deg); }
    else { snprintf(v, sizeof v, "-"); }
    line("strip bearing", v);
    if(!sw.wind_valid) {
        line("wind along deck", "-");
        line("wind across deck", "-");
        return;
    }
    /* Spelled out, not signed: +across blows toward the pilot's left, so it reads
       "from the left" ([grndlog]'s arm=, #1290). */
    char w[64];
    snprintf(w, sizeof w, "%.1f m/s %s", std::fabs(sw.along),
             sw.along >= 0.0 ? "tailwind" : "headwind");
    line("wind along deck", w);
    snprintf(w, sizeof w, "%.1f m/s %s", std::fabs(sw.across),
             std::fabs(sw.across) < 0.05 ? "none"
                                         : (sw.across >= 0.0 ? "from the left"
                                                             : "from the right"));
    line("wind across deck", w);
}

// Walk the frame tree: a body's inertial frame has TWO kinds of children -- its own
// spin frame (skipped, or this recurses forever) and orbiting bodies' frames.
// `seen` guards a cyclic orbit pair (#129).
void atlasWalk(const System &sys, const TerrainBody *b, int depth,
               const AtlasFilter &f,
               const std::map<std::string, std::set<AtlasSlot>> &covered,
               size_t total, std::vector<AtlasRow> &out,
               std::set<const TerrainBody *> &seen) {
    if(!seen.insert(b).second) { return; }
    AtlasRow r;
    r.rawName = b->name;   // the plain name, for the detail-pane selection key
    r.title = b->name;
    std::string name;
    name.append((size_t)depth * kAtlasIndent, ' ');
    name += b->name;
    if(sys.home == b) { name += "  (home)"; }

    /* #886: the SAME station set the map marks (collectMapStations, #872); #1294's
       site rows keep the set-equality against --mapbldg. */
    std::vector<AtlasRow> subs;
    std::vector<AtlasRow> grounds;
    int nStations = 0;   // the counts the body row prints, filter or no filter (#1334)
    int nSites = 0;
    for(const StaticBuilding *sb : b->pads) {
        if(sb == nullptr) { continue; }
        const bool driven = sb->driven();
        if(driven && sb->orbital && sb->orbMu <= 0.0) { continue; }
        AtlasRow s;
        s.station = driven;
        s.site = !driven;
        /* One vocabulary with the VAB picker and the target list (#1282). */
        const char *tag = siteKindTag(*sb);
        s.stationKind = driven ? (sb->orbital ? "orbit" : "air")
                               : (tag != nullptr ? tag : "pad");
        s.rawName = sb->id;             // unique across the system (parse refuses a clash)
        s.title = sb->display_name;
        s.name = std::string((size_t)(depth + 1) * kAtlasIndent, ' ')
               + sb->display_name;
        if(driven) { stationDossier(*sb, *b, s.facts); }
        else { siteDossier(*sb, *b, s.facts); }
        if(driven) { nStations++; } else { nSites++; }
        /* #1334: the filter drops the ROW, not the fact above it. */
        const bool show = driven ? f.stations
                                 : (s.stationKind == "runway" ? f.runways : f.pads);
        if(show) { (driven ? subs : grounds).push_back(std::move(s)); }
    }
    r.stations = nStations;
    r.sites = nSites;
    if(r.stations > 0) { name += "  (S)"; }
    r.name = std::move(name);
    r.valueWord = valueWord(b->science_mult);
    r.valueExact = b->science_mult;
    // 0 = where you start (home) or the reference (the star): no approach.
    r.dv = (b->transfer_dv <= 0.0) ? 0
                                   : (long)std::lround(b->transfer_dv / 50.0) * 50;
    auto it = covered.find(b->name);
    const size_t cov = (it != covered.end()) ? it->second.size() : 0;
    r.discovered = (int)std::min<size_t>(100, (size_t)std::lround(100.0 * cov / total));
    atlasDossier(*b, r.facts);
    /* #1329: strips listed worst-across-first; stripWind is recomputed here so it
       stays identical to the site row's by construction. */
    struct StripRow {
        double across;
        std::string name;
        std::string text;
    };
    std::vector<StripRow> strips;
    for(const StaticBuilding *sb : b->pads) {
        if(sb == nullptr || sb->driven() || !sb->isRunway() || !f.runways) { continue; }
        const StripWind sw = stripWind(*sb);
        char sv[96];
        if(!sw.wind_valid) {
            fmtRow(sv, sizeof sv, "-");
        } else {
            fmtRow(sv, sizeof sv, "%.1f across (%s), %.1f %s", fabs(sw.across),
                   fabs(sw.across) < 0.05 ? "none" : (sw.across >= 0.0 ? "left" : "right"),
                   fabs(sw.along), sw.along >= 0.0 ? "tailwind" : "headwind");
        }
        strips.push_back(StripRow{ sw.wind_valid ? fabs(sw.across) : -1.0,
                                   sb->display_name, sv });
    }
    if(!strips.empty()) {
        std::sort(strips.begin(), strips.end(),
                  [](const StripRow &x, const StripRow &y) {
            if(x.across != y.across) { return x.across > y.across; }
            return x.name < y.name;   // a tie, and the windless tail, keep one stable order
        });
        r.facts.push_back(AtlasFact{ "strips, worst across first", std::string(), true });
        for(const StripRow &s : strips) {
            r.facts.push_back(AtlasFact{ s.name, s.text, false });
        }
    }
    out.push_back(std::move(r));
    // Stations first: the short interesting set should not be scattered through
    // the strips.
    for(AtlasRow &s : subs) { out.push_back(std::move(s)); }
    for(AtlasRow &s : grounds) { out.push_back(std::move(s)); }

    if(b->frame == nullptr) { return; }
    for(const Frame *child : b->frame->children) {
        if(child == nullptr || child->body == nullptr) { continue; }
        if(child->rotating) { continue; }
        /* #1334: "moons" is the authored class, not a guess from depth -- hiding moons
           must not hide the home planet. */
        if(!f.moons && child->body->type == BodyType::Moon) { continue; }
        atlasWalk(sys, child->body, depth + 1, f, covered, total, out, seen);
    }
}
}   // namespace

static void buildAtlasRows(Game &g) {
    const System &sys = g.sys;
    g.atlasRows.clear();
    g.atlasRowsVersion = g.science.version;
    if(sys.root == nullptr) { return; }

    // BIOMES are not separate slots, so a biome-rich body reads lower than its true
    // fraction -- the % is a floor.
    std::map<std::string, std::set<AtlasSlot>> covered;
    for(const Experiment &e : g.science.recovered) {
        if(defFor(e.type) == nullptr) { continue; }
        covered[e.body].emplace(AtlasSlot{ e.type, (int)e.situation });
    }
    const size_t total = atlasTotalSlots();

    std::set<const TerrainBody *> seen;
    atlasWalk(sys, sys.root, 0, g.atlasFilter, covered, total, g.atlasRows, seen);
    g.atlasRowsFilter = g.atlasFilter;   // the cache belongs to this filter (#1334)
}

void drawResearchAtlas(Game &g) {
    drawWin(g, W_ResearchAtlas, [&] {
        const System &sys = g.sys;
        if(sys.root == nullptr) {
            ImGui::TextDisabled("No system loaded.");
            return;
        }
        /* Self-heal: rebuild if the career log or the Show: filter moved (#1334). A
           click lands on the next frame, so nothing reads stale to a player. */
        if(g.atlasRowsVersion != g.science.version ||
           !(g.atlasRowsFilter == g.atlasFilter)) {
            buildAtlasRows(g);
        }
        if(g.atlasRows.empty()) {
            ImGui::TextDisabled("No bodies in this system.");
            return;
        }

        // Selection is a NAME key (not an index), so it survives row rebuilds.
        static std::string selected;
        auto findRow = [&](const std::string &n) -> const AtlasRow * {
            for(const AtlasRow &r : g.atlasRows) {
                if(r.rawName == n) { return &r; }
            }
            return nullptr;
        };
        if(findRow(selected) == nullptr) {
            const AtlasRow *home = sys.home ? findRow(sys.home->name) : nullptr;
            selected = (home != nullptr) ? home->rawName
                                         : g.atlasRows.front().rawName;
        }

        /* Δ, × and — render in the bundled DejaVuSansMono; a --font override lacking
           them shows tofu. */
        ImGui::TextUnformatted("Show:");
        struct ShowToggle { const char *label; bool *on; const char *tip; };
        const ShowToggle shows[] = {
            {"moons", &g.atlasFilter.moons,
             "bodies that orbit a planet (their own moons go with them)"},
            {"space stations", &g.atlasFilter.stations,
             "driven platforms -- orbit and air (#886)"},
            {"runways", &g.atlasFilter.runways,
             "strips, and a body's strip-wind rows with them (#1329)"},
            {"launch pads", &g.atlasFilter.pads,
             "sites that stand a hull up instead of laying it on a deck"},
        };
        for(const ShowToggle &t : shows) {
            if(&t != &shows[0]) { ImGui::SameLine(); }
            ImGui::Checkbox(t.label, t.on);
            ImGui::SetItemTooltip("%s", t.tip);
        }
        ImGui::Separator();

        // Two side-by-side children, not a table: a table cell cannot fill the height.
        const float availW = ImGui::GetContentRegionAvail().x;
        const float listW =
            std::min(ImGui::GetFontSize() * 16.0f, availW * 0.30f);
        ImGui::BeginChild("##atlasList", ImVec2(listW, 0.0f), false);
        for(const AtlasRow &r : g.atlasRows) {
            const bool sel = (r.rawName == selected);
            // Station rows wear the map's cyan (#872) so they read as the same thing.
            if(r.station) { ImGui::PushStyleColor(ImGuiCol_Text, kStationRgba); }
            if(ImGui::Selectable(r.name.c_str(), sel)) {
                selected = r.rawName;
            }
            if(r.station) { ImGui::PopStyleColor(); }
        }
        ImGui::EndChild();

        ImGui::SameLine(0.0f, ImGui::GetStyle().ItemSpacing.x);

        ImGui::BeginChild("##atlasDetail", ImVec2(0.0f, 0.0f), false);
        const AtlasRow *row = findRow(selected);
        if(row == nullptr) {
            ImGui::TextDisabled("(not in this system)");
        } else {
            ImGui::Text("%s", row->title.c_str());
            ImGui::Separator();
            if(ImGui::BeginTable("##atlasDetailRows", 2,
                                 ImGuiTableFlags_BordersInner)) {
                ImGui::TableSetupColumn("label",
                                        ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableSetupColumn("value",
                                        ImGuiTableColumnFlags_WidthStretch);
                /* Stations and sites have no tier, approach Δv or slots: dashes would
                   pretend to be measurements. */
                if(!row->station && !row->site) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted("research weight");
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted(row->valueWord.c_str());
                    ImGui::SetItemTooltip("×%.1f of home", row->valueExact);
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted("approach Δv");
                    ImGui::TableNextColumn();
                    if(row->dv <= 0) { ImGui::TextDisabled("\xe2\x80\x94"); }  // "—"
                    else { ImGui::Text("%ld m/s", row->dv); }
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted("science found");
                    ImGui::TableNextColumn();
                    ImGui::Text("%d%%", row->discovered);
                }
                // Pre-built strings, so this window and --atlas-dump print the same text.
                for(const AtlasFact &fa : row->facts) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    if(fa.header) {
                        ImGui::TextDisabled("%s", fa.label.c_str());
                        continue;
                    }
                    ImGui::TextUnformatted(fa.label.c_str());
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted(fa.value.c_str());
                }
                ImGui::EndTable();
            }
        }
        ImGui::EndChild();
    });
}

/* --atlas-dump MS: every Atlas row to stdout -- the SAME pre-built strings the window
   draws, for e2e to pin. */
void dumpAtlas(Game &g) {
    buildAtlasRows(g);
    /* #1334: the hidden list prints ONLY when a class is filtered out, so the default
       dump stays byte-for-byte what the cases pin. */
    if(!g.atlasFilter.allShown()) {
        const std::pair<const char *, bool> off[] = {
            {"moons", !g.atlasFilter.moons},
            {"stations", !g.atlasFilter.stations},
            {"runways", !g.atlasFilter.runways},
            {"pads", !g.atlasFilter.pads},
        };
        printf("[atlas] hidden=");
        bool first = true;
        for(const auto &[word, isOff] : off) {
            if(!isOff) { continue; }
            printf("%s%s", first ? "" : ",", word);
            first = false;
        }
        printf("\n");
    }
    for(const AtlasRow &r : g.atlasRows) {
        if(r.station) {
            /* One station per row (#886); the display name is quoted: it holds spaces. */
            printf("[atlas]   station id=%s kind=%s name=\"%s\"\n",
                   r.rawName.c_str(), r.stationKind.c_str(), r.title.c_str());
        } else if(r.site) {
            /* A ground site (#1294), deliberately NOT "station" (#886's case holds
               station rows equal to the map's marks). */
            printf("[atlas]   site id=%s kind=%s name=\"%s\"\n",
                   r.rawName.c_str(), r.stationKind.c_str(), r.title.c_str());
        } else {
            printf("[atlas] %s weight=%s approach_dv=%ld discovered=%d%%",
                   r.rawName.c_str(), r.valueWord.c_str(), r.dv, r.discovered);
            // The window's "(S)", in a face a test can read.
            if(r.stations > 0) { printf(" stations=%d", r.stations); }
            if(r.sites > 0) { printf(" sites=%d", r.sites); }
            printf("\n");
        }
        // A station's facts sit one rung deeper, as its row does in the tree.
        const char *ind = (r.station || r.site) ? "    " : "  ";
        for(const AtlasFact &fa : r.facts) {
            if(fa.header) { printf("[atlas] %s[%s]\n", ind, fa.label.c_str()); }
            // 26 wide fits the longest label, "ground anchor (sea level)" (#793).
            else { printf("[atlas] %s%-26s %s\n", ind, fa.label.c_str(),
                                            fa.value.c_str()); }
        }
    }
    fflush(stdout);
}

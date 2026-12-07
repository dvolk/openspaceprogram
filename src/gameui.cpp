// gameui.cpp -- the ImGui UI pass (declared in gameui.h).
#include "gameui.h"

#include <algorithm>
#include <cassert>
#include <cstdarg>   // va_list for fmtRow
#include <climits>
#include <cmath>
#include <cstring>
#include <numbers>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <vector>

#include "calendar.h"    // CalTime
#include "constants.h"   // kSurfaceModeAlt (the HUD's surface/orbital flip), map zoom bounds
#include "drag.h"        // airTemperature/airPressure/airSoundSpeed (the world-info air rows)
#include "solar.h"       // solarFlux/blackbodyTemperature (the atlas' starlight rows, #687).
                         // The same helpers --solar-log bills parts with, so the dossier and
                         // the log cannot drift into two different versions of one law.
#include "insolation.h"  // starFromBody/subsolarLonLat: the clock's solar row is the same
                         // subsolar point the calendar sweeps and the map bakes (#724).
#include "groundtemp.h"  // groundTemperature/groundAnchor_K: the dossier's ground-swing row
                         // (#724 rung C), the same law utils/ground_model.py authored f with.
#include "vehicle.h"     // dragAtm: the same AtmosphereParams -> DragAtmosphere seam the
                         // flight model uses. It reached here through gameui.h -> game.h;
                         // say it out loud, or a header shuffle breaks the atlas rows.
#include "angmath.h"     // acosUnit: the one acos(clamp) spelling (#622)
#include "version.h"     // VERSION
#include "physics.h"     // GetAngVelocity
#include "siminput.h"    // the --sim-press / --sim-mouse queues
#include "uiinput.h"     // uiCombo: a Combo --ui-click can otherwise not name (#251)
#include "fmt.h"         // fmt_dist / fmt_time
#include "orbitsample.h" // OrbitSampleCache + open-arc sampling
#include "orbitmap.h"    // OrbitMap + contrastingColor
#include "equirect.h"    // equirectLonLat / equirectDir
#include "hsi.h"         // the HSI window's heading-and-landing readout (#1243)
#include "surfmap.h"     // surfmapShade / surfmapWraps + surfmapCompute
#include "texture.h"     // make_texture_r8
#include "vab.h"         // the editor ops (drawVabUI)
#include "buildings.h"   // the atlas's ground-site rows: stripWind, isRunway (#1294)
#include "render.h"      // updateShipView (re-take a stale g.hud.view snapshot)
#include "staging.h"     // computeStaging
#include "shipdef.h"     // list_vab_vehicle_defs
#include "resdir.h"      // resdir::path
#include "settings.h"    // kTerrainPxMin/Max (the Settings ladder's bounds)
#include "system.h"      // list_systems
#include "save.h"        // save_game / load_game / list_saves / delete_save
#include "datadir.h"     // the saves/ directory's location

#include "../middleware/imgui/imgui.h"
#include "../middleware/implot/implot.h"

// GLM's gtx extensions (glm::angle in ORBITAL) hard-error without this.
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/vector_angle.hpp>

namespace {
/* Viridis colormap: 11 anchor stops, linearly interpolated. t in [0,1]
   -> 0xAARRGGBB. */
const unsigned char kViridis[11][3] = {
    { 68,   1,  84}, { 72,  40, 120}, { 62,  74, 137}, { 49, 104, 142},
    { 38, 130, 142}, { 33, 145, 140}, { 31, 160, 136}, { 53, 183, 121},
    {110, 206,  88}, {181, 222,  43}, {253, 231,  37}};
unsigned int ramp_color(float t) {
    if(t < 0.0f) { t = 0.0f; }
    if(t > 1.0f) { t = 1.0f; }
    const float f = t * 10.0f;
    const int i = f < 10.0f ? (int)f : 9;
    const float u = f - (float)i;
    const unsigned char r =
        (unsigned char)(kViridis[i][0] * (1.0f - u) + kViridis[i + 1][0] * u);
    const unsigned char g =
        (unsigned char)(kViridis[i][1] * (1.0f - u) + kViridis[i + 1][1] * u);
    const unsigned char b =
        (unsigned char)(kViridis[i][2] * (1.0f - u) + kViridis[i + 1][2] * u);
    return 0xff000000u | (unsigned int)b << 16 | (unsigned int)g << 8 | r;
}
} // namespace

/* Part card's physical lines, shared by flight and VAB windows: size and role.
   Mass and contents stay with the callers -- flight reads the live Part, the VAB
   reads the def plus its launch fill. */
static void drawPartPhysique(const PartDef &def) {
    /* uiText for the whole card (#333): a plain Text row is invisible to
       --ui-list, so tests cannot see deleted lines. */
    uiText("Size: %.1fm dia x %.1fm", def.radius * 2.0, def.height);
    if(def.torque > 0.0) {
        /* The rating is PER DRUM and the housing says how many it holds (#593):
           quoting one number hides the triad-vs-single-drum difference. */
        uiText("Torque: %.0fN m%s (reaction wheel)", def.torque,
               def.wheel_axes == 3 ? " per drum x3" : "");
    }
    if(def.jet) {
        uiText("Jet: %.0fN static in 1.225 kg/m3 air, air-breathing"
               " (%.2fkg/s jet fuel there, intake %.2fm^2, %.0fm/s exhaust)",
               def.jet_fan_thrust, def.propellant_rate[(int)ResourceType::JetFuel],
               def.jet_intake_area, def.exhaust_velocity);
        /* #1207: the mouth is what the single-stream burn law meters against, so show
           its share of the frontal disc; and past exhaust_velocity thrust is zero --
           the stream cannot overtake the hull, so the rating is the envelope. */
        const double disc = glm::pi<double>() * def.radius * def.radius;
        if(def.jet_intake_area > 0.0) {
            uiText("Intake: mouth is %.0f%% of its %.2fm2 disc; thrust falls to nothing"
                   " at %.0fm/s", 100.0 * def.jet_intake_area / disc, disc,
                   def.exhaust_velocity);
        } else {
            uiText("Intake: none declared -- this jet's thrust does not come from air");
        }
    } else if(def.totalPropellantRate() > 0.0 && def.exhaust_velocity > 0.0) {
        uiText("Thrust: %.0fN (%.1fkg/s @ %.0fm/s)",
               def.fullThrust(), def.totalPropellantRate(), def.exhaust_velocity);
    }
    /* Electrical (#644), in the terms the flight balance prints. The wheel row is the
       HOUSING's package figure stated as a peak (#593): since #648 the housing bills
       what its drums DELIVER, so this is one drum at full demand, not a standing
       charge. Command pods show it too -- the rule is the torque, not the type (#596). */
    if(const double act = def.powerActiveW(); act > 0.0) {
        uiText("Power: %.0f W while commanding (one drum at full demand)", act);
    }
    if(const double always = def.powerConstW(); always > 0.0) {
        uiText("Power: %.0f W constant (life support)", always);
    }
    if(const double gen = def.powerGenW(); gen > 0.0) {
        uiText("Power: +%.0f W generated", gen);
    }
}

// Cached orbit samplings keyed on the object's pointer; valid only
// while it is on a fixed Keplerian conic. See OrbitSampleCache.
static std::map<const void *, OrbitSampleCache> orbit_caches;

// Map content rect (screen px) for view culling.
struct MapViewRect {
    float l, t, r, b;
    bool contains(float x, float y, float margin) const {
        return x >= l - margin && x <= r + margin &&
               y >= t - margin && y <= b + margin;
    }
    // Conservative: does a disc (cx,cy) of radius r_px intersect the rect?
    bool hitsDisc(float cx, float cy, float r_px) const {
        if(r_px < 0.0f) { return cx >= l && cx <= r && cy >= t && cy <= b; }
        return cx + r_px >= l && cx - r_px <= r &&
               cy + r_px >= t && cy - r_px <= b;
    }
};

// The equal-anomaly samples exclude the body, so start the polyline at the
// nearest sample and walk around: else the chord near the marker misses it.
static void drawOrbitThroughBody(ImDrawList *dl, const OrbitMap &map,
                                 const std::vector<glm::dvec3> &cpts_p,
                                 const glm::dmat3 &O, const glm::dvec3 &P,
                                 const glm::dvec3 &cpos_p,
                                 ImU32 col, float thickness) {
    const size_t n = cpts_p.size();
    if(n < 2) { return; }
    size_t k = 0;
    double best = 1e300;
    for(size_t i = 0; i < n; i++) {
        const glm::dvec3 d = cpts_p[i] - cpos_p;
        const double d2 = glm::dot(d, d);
        if(d2 < best) { best = d2; k = i; }
    }
    const glm::dvec3 dkm = cpts_p[(k + n - 1) % n] - cpos_p;
    const glm::dvec3 dkp = cpts_p[(k + 1) % n] - cpos_p;
    const size_t start = (glm::dot(dkp, dkp) < glm::dot(dkm, dkm))
                             ? (k + 1) % n
                             : k;
    // Reused across bodies: one buffer for the whole map pass.
    static thread_local std::vector<glm::dvec3> cpts;
    cpts.clear();
    cpts.reserve(n + 1);
    cpts.push_back(cpos_p);
    for(size_t j = 0; j < n; j++) { cpts.push_back(cpts_p[(start + j) % n]); }
    // Transform parent -> focus in one pass; index 0 is the body, then the walk.
    static thread_local std::vector<glm::dvec3> cpts_f;
    cpts_f.clear();
    cpts_f.reserve(n + 1);
    for(const glm::dvec3 &p : cpts) { cpts_f.push_back(O * p + P); }
    map.drawOrbit(dl, cpts_f, col, thickness, /*closed=*/true, /*start=*/0);
}

// How far the quiet rails sit from the canvas (see quietRgba): #17 on the black
// Tracking map, #26 on the dark theme's 0.06 canvas, #D9 on the light style's 0.94.
// One knob for both map windows; the live look is what sets it.
static constexpr float kMinorQuiet = 0.090f;

// On-screen radius (px) at which a body's disc hides a name: below it a dot only
// blocks names that do not outrank it, above it blocks every name.
constexpr float kDiscBlocksNamesPx = 10.0f;

// Which name wins a contested patch of map (lower wins): the plan the player is making
// first, then the bodies they plan AROUND, then the body they are orbiting, then the
// rest of the catalogue by type, rocks last. Same catalogue weight the rails use for
// quiet-vs-bright.
enum : unsigned char {
    kLabelXfer   = 0,   // the transfer leg's arrival note
    kLabelTarget = 1,   // the body the plan points at
    kLabelFocus  = 2,   // the body this map is centred on: the one being orbited
    kLabelShip   = 3,   // another of the player's craft
    kLabelStation= 4,   // an orbital or air platform: a place to fly TO (#872)
    kLabelStar   = 5,
    kLabelPlanet = 6,
    kLabelMoon   = 7,
    kLabelDwarf  = 8,
    kLabelComet  = 9,
    kLabelRock   = 10,  // asteroids, and anything the catalogue adds later
};
static unsigned char labelPriority(const TerrainBody *b, bool selected, bool focus) {
    if(selected) { return kLabelTarget; }
    if(focus) { return kLabelFocus; }
    switch(b->type) {
        case BodyType::Star:        return kLabelStar;
        case BodyType::Planet:      return kLabelPlanet;
        case BodyType::Moon:        return kLabelMoon;
        case BodyType::DwarfPlanet: return kLabelDwarf;
        case BodyType::Comet:       return kLabelComet;
        default:                    return kLabelRock;
    }
}

// Map text is COLLECTED and flushed after all lines: rails draw in body order, so
// inline text gets painted over by later bodies' rails. The arena copy outlives
// the call (transfer labels are stack buffers). One name per patch, claimed in
// priority order; kMaxMapLabels caps the pile, dropping the least important first.
static constexpr size_t kMaxMapLabels = 160;
struct MapLabelPass {
    struct Item {
        MapLabelCand cand;
        ImU32 col;
        uint16_t off;             // into arena
    };
    std::vector<Item> items;
    std::vector<char> arena;
    // Discs the map draws that are not label candidates -- the player's own marker
    // above all -- so a name cannot print across them.
    std::vector<MapLabelCand> blocked;
    // Opaque body discs, held back so the orbit lines go DOWN first. A body is solid
    // and nearer than any line crossing it, so a rail drawn over the sun reads as a
    // gap in the sun. The catalogue is walked star -> planets -> moons and the focus is
    // queued last, which is the order they must land in.
    struct Disc { ImVec2 at; float r_px; ImU32 col; };
    std::vector<Disc> discs;

    void add(const ImVec2 &dot, float r_px, ImU32 col, const char *text,
             unsigned char prio) {
        const size_t len = std::strlen(text);
        // Item::off is uint16_t: drop the name rather than wrap into another's.
        if(arena.size() + len + 1 > 0xFFFFu) { return; }
        const uint16_t off = (uint16_t)arena.size();
        arena.insert(arena.end(), text, text + len + 1);   // the NUL travels too
        items.push_back({{dot, ImGui::CalcTextSize(text), r_px, prio}, col, off});
    }
    // A marker that is not a label candidate. A name crosses it only when it
    // outranks `prio` (LabelGrid::freeBox); tier 0 blocks every name. No default
    // on purpose: every call site says which.
    void block(const ImVec2 &dot, float r_px, unsigned char prio) {
        blocked.push_back({ dot, ImVec2(0.0f, 0.0f), r_px, prio });
    }
    void disc(const ImVec2 &at, float r_px, ImU32 col) {
        discs.push_back({ at, r_px, col });
    }
    // Call where the window's LINES end: queued discs land as one solid layer under
    // the markers and names drawn after. flush() asserts the queue is empty.
    void flushDiscs(ImDrawList *dl) {
        for(const Disc &d : discs) { dl->AddCircleFilled(d.at, d.r_px, d.col); }
        discs.clear();
    }
    void reset() { items.clear(); arena.clear(); blocked.clear(); discs.clear(); }
    // `focus` is the map's centre in screen px: names sit on the far side of their
    // marker from it, which is what keeps them from sliding across a dot mid-pan.
    void flush(ImDrawList *dl, const MapViewRect &view, const ImVec2 &focus) {
        assert(discs.empty() && "map discs must be flushed before the names");
        const ImVec4 rect(view.l, view.t, view.r, view.b);
        // kLabelTarget: the transfer note and the target's name get the map's other
        // side rather than disappearing off its edge. Everything below that tier is
        // dropped when its one slot does not fit.
        // Scratch reused across the two map windows (#964): safe because they draw
        // in turn on one thread and this is consumed before flush() returns.
        static thread_local std::vector<MapLabelPlaced> placed;
        placeMapLabelsInto(placed, items, blocked, rect, focus,
                           kMaxMapLabels, 1.0f, 4.0f, 32.0f, kLabelTarget);
        for(const MapLabelPlaced &p : placed) {
            const Item &it = items[(size_t)p.cand];
            dl->AddText(p.at, it.col, arena.data() + it.off);
        }
        placed.clear();   // its cands point at items, which reset() empties right here
        reset();     // capacity is what is reused; the callers keep one per window
    }
};

// --- Flight map legend (mode 0) -------------------------------------------------
// Legend glyph shapes: each one is the shape the map actually draws for that kind (see
// the drawing lambda in drawUIMap), not a generic chip.
enum LegSwatch : unsigned char { kLegDot, kLegRing, kLegRingDot, kLegLine };
// 8 px across: the dot and ring glyph width (r = 4); see legendItemW.
static constexpr float kLegSwatchPx = 8.0f;
// Colors live in the window palette (leg_col in drawUIMap), resolved by index --
// the row-width pass and the drawing cannot drift apart. No entry for the faint
// asteroid/comet rails: same rail as "body" at a lower tier, and its colour is a
// small offset off the canvas, so a chip of it would be unreadable (#911).
static const struct { const char *label; LegSwatch kind; } kMapLegend[] = {
    { "you",     kLegRingDot },
    { "ship",    kLegDot },
    { "station", kLegDot },
    { "xfer",    kLegLine },
    { "body",    kLegDot },
    { "apsides", kLegDot },
    { "AN",      kLegRing },
    { "DN",      kLegRing },
};
constexpr size_t kMapLegendN = sizeof(kMapLegend) / sizeof(kMapLegend[0]);
// leg_col[] in drawUIMap is bound to this table by ORDER alone, so a new entry with no
// palette slot would silently draw a black swatch. Tripwire it instead.
static_assert(kMapLegendN == 8, "add the matching colour to leg_col in drawUIMap");

// The station marker, shared by both map windows, the legend and the --map-dump row:
// cyan, so it reads as neither your own conic (green) nor another hull (orange) (#872).
static constexpr ImVec4 kStationRgba(0.35f, 0.78f, 0.86f, 1.0f);

// imgui does NOT wrap a SameLine row -- it lays items past the work rect and the
// window clips them -- so the legend's width must be known before drawing: the map
// reserves exactly the rows the legend needs.
static float legendItemW(const char *label) {
    // Swatch, the inner gap that attaches the label to it (imgui uses ItemInnerSpacing
    // for a label beside its widget, not ItemSpacing), and the text. The gap to the
    // NEXT item is ItemSpacing.x, which legendRowsFor adds between items.
    return kLegSwatchPx + ImGui::GetStyle().ItemInnerSpacing.x
         + ImGui::CalcTextSize(label).x;
}
static int legendRowsFor(float avail_w) {
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    int rows = 1;
    float row_w = 0.0f;
    for(const auto &e : kMapLegend) {
        const float w = legendItemW(e.label);
        if(row_w > 0.0f && row_w + gap + w > avail_w) { ++rows; row_w = 0.0f; }
        row_w += (row_w > 0.0f ? gap : 0.0f) + w;
    }
    return rows;
}

// One visible body's map geometry, computed once per frame. The rails then draw in two
// passes -- quiet first, bright second -- and the discs, rings and names come after
// both, so the pass order is what the eye needs instead of catalogue order.
struct BodyRail {
    const std::vector<glm::dvec3> *pts;   // this body's orbit_caches entry (stable:
                                          // std::map, and each cache is sampled once)
    glm::dmat3 O;                          // parent -> focus
    glm::dvec3 P;                          // parent in the focus's frame
    glm::dvec3 cpos_p;                     // body in the parent's frame (rail start)
    glm::dvec3 cpos_f;                     // body in the focus's frame
    ImVec2 body_px;
    const char *name;                      // b->name, alive all frame
    double radius, soi;
    float body_r_px;
    unsigned char prio;    // labelPriority(): who keeps their name in a crowd
    bool faint;      // asteroid/comet rail: quiet, and drawn under the others
    bool selected;   // the transfer target: bright, and never culled
};

// Sampled from each rail's IMMUTABLE epoch state (not the live rail -- that is
// what makes the cache hit), then rotated into the focus's frame. Labels go to
// `labels`: the caller flushes them after the ship's orbit and transfer leg.
static void drawSystemBodyOrbits(Game &g, TerrainBody *focus,
                                 const OrbitMap &map, ImDrawList *dl,
                                 const MapViewRect &view, double map_scale,
                                 TerrainBody *sel_body,
                                 ImU32 col_child, ImU32 col_minor,
                                 ImU32 col_sel, ImU32 ink,
                                 ImU32 soi_col, MapLabelPass &labels) {
    std::vector<TerrainBody *> &planets = g.sys.bodies;
    // The star has no parent, so the loop below skips it: draw its disk + label here.
    if(TerrainBody *sun = g.sys.root; sun && sun != focus && sun->frame) {
        const glm::dvec3 sun_f = sun->frame->GetPositionRelTo(focus->frame);
        const ImVec2 sun_px = map.px(sun_f);
        const float sun_r_px = map.bodyRadiusPx(sun->radius, 4.0f);
        if(view.hitsDisc(sun_px.x, sun_px.y, sun_r_px)) {
            const ImU32 col_sun =
                ImGui::GetColorU32(ImVec4(1.0f, 0.85f, 0.45f, 1.0f));
            // Held back with the other body discs: the sun is solid, rails go under it.
            labels.disc(sun_px, sun_r_px, col_sun);
            // Nothing is written on the star, whatever tier the name is: near-white ink
            // on pale yellow is unreadable.
            labels.block(sun_px, sun_r_px, 0);
            if(view.contains(sun_px.x, sun_px.y, sun_r_px)) {
                labels.add(sun_px, sun_r_px, ink, sun->name.c_str(), kLabelStar);
            }
        }
    }
    static thread_local std::vector<BodyRail> rails;
    rails.clear();
    bool focus_rail = false;
    for(auto *b : planets) {
        Frame *parent = (b->frame && b->frame->parent) ? b->frame->parent : nullptr;
        const double mu_c = b->frame ? b->frame->parent_mu : 0.0;
        if(!parent || mu_c <= 0.0) continue;                // star / non-orbiting
        if(parent->soi / map_scale < 10.0) continue;        // LOD: orbit < 10 px
        // The rail epoch is the fixed conic in the LOCAL plane; `orient` carries the
        // tilt into the parent.
        const glm::dmat3 &Rloc = b->frame->orient;
        const glm::dvec3 epos_p = Rloc * b->frame->orbit_pos0;
        const glm::dvec3 evel_p = Rloc * b->frame->orbit_vel0;
        // Cheap size for cull + sample-count LOD, before any Kepler work.
        double sma = 0.0, apo = -1.0;
        orbitConicSize(epos_p, evel_p, mu_c, sma, apo);
        const glm::dmat3 O = parent->GetOrientRelTo(focus->frame); // parent -> focus
        const glm::dvec3 P = parent->GetPositionRelTo(focus->frame);
        // The ellipse sits within apoapsis of the parent, so a miss on that disc skips
        // the body.
        const glm::dvec3 cpos_p = b->frame->GetPositionRelTo(parent); // parent frame
        const glm::dvec3 cpos_f = O * cpos_p + P;
        const ImVec2 parent_px = map.px(P);
        const ImVec2 body_px = map.px(cpos_f);
        const float apo_px = (apo > 0.0) ? (float)(apo / map_scale) : 1e9f;
        const bool selected = (b == sel_body);
        if(!selected && !view.hitsDisc(parent_px.x, parent_px.y, apo_px)) {
            continue;
        }
        const int N = orbitSamplesForRadius(apo_px);
        const std::vector<glm::dvec3> &cpts_p =
            orbit_caches[(const void *)b].sample(epos_p, evel_p, mu_c, N);
        if(cpts_p.empty()) continue;
        const bool minor = (b->type == BodyType::Asteroid
                            || b->type == BodyType::Comet);
        const float min_r = selected ? 5.0f : 3.0f;
        if(b == focus) { focus_rail = true; }
        rails.push_back({&cpts_p, O, P, cpos_p, cpos_f, body_px, b->name.c_str(),
                         b->radius, b->frame->soi,
                         map.bodyRadiusPx(b->radius, min_r),
                         labelPriority(b, selected, b == focus),
                         /*faint=*/ minor && !selected, selected});
    }
    /* Asteroid and comet rails are BACKGROUND: drawn FIRST (same-width lines drawn
       last read as gaps in the planet's orbit) and a shade closer to the canvas --
       near-parabolic comets otherwise needle across any map, since the cull is an
       apoapsis disc. Dots, rings and labels stay at full prominence. */
    for(const BodyRail &r : rails) {
        if(r.faint) {
            drawOrbitThroughBody(dl, map, *r.pts, r.O, r.P, r.cpos_p,
                                 col_minor, 1.0f);
        }
    }
    for(const BodyRail &r : rails) {
        if(r.faint) { continue; }
        drawOrbitThroughBody(dl, map, *r.pts, r.O, r.P, r.cpos_p,
                             r.selected ? col_sel : col_child,
                             r.selected ? 2.0f : 1.0f);
    }
    for(const BodyRail &r : rails) {
        const ImU32 ccol = r.selected ? col_sel : col_child;
        // Disk at the body's TRUE radius, floored so it stays visible zoomed out.
        // Queued, not drawn: the rails of every body in the catalogue are down by now,
        // and a disc sitting on top of them is what makes a body look solid.
        labels.disc(r.body_px, r.body_r_px, ccol);
        // A dot blocks only lower-ranked names; a disc this wide is not a dot and
        // blocks every name (ink-on-grey is unreadable).
        if(r.body_r_px >= kDiscBlocksNamesPx) { labels.block(r.body_px, r.body_r_px, 0); }
        if(r.selected) {
            dl->AddCircle(r.body_px, r.body_r_px + 4.0f, ccol, 0, 1.0f);
        }
        // The dot on screen is enough: MapLabelPass picks the side and drops a name
        // whose every slot would hang off the clipped map.
        if(view.contains(r.body_px.x, r.body_px.y, r.body_r_px)) {
            labels.add(r.body_px, r.body_r_px, ink, r.name, r.prio);
        }
        if(r.soi > 0.0) {
            const float soi_px = (float)(r.soi / map_scale);
            if(soi_px >= 1.0f && soi_px <= 4000.0f) {
                map.drawRing(dl, r.cpos_f, r.soi, soi_col, 1.0f);
            }
        }
    }
    // A focus with no rail never got a name from the loop above -- the star has no
    // parent, and a body whose SOI is under 10 px is LOD-cut. The map is centred on it,
    // so the one body the player is orbiting would be the only unlabelled thing on it.
    if(focus && focus->frame && !focus_rail) {
        labels.add(map.px(glm::dvec3(0.0, 0.0, 0.0)),
                   map.bodyRadiusPx(focus->radius, 4.0f),
                   ink, focus->name.c_str(), kLabelFocus);
    }
}

/* Stations a map should mark: the DRIVEN buildings (#872) the Surface Map refuses
   (a driven building has no fixed ground place). One collector feeds both map
   windows and --map-dump, so the pinned case cannot drift from the player's view.
   Air platforms drift with the wind: no conic, marker and name only. The returned
   reference is valid only until the next call. */
struct MapStationMark {
    const StaticBuilding *b;
    glm::dvec3 pos;                            // the focus's frame, i.e. map space
    const std::vector<glm::dvec3> *conic;      // null for an air platform
    double peri_r = 0.0;                       // |conic[0]|: where the sample starts,
                                               // i.e. periapsis (0.0 with no conic)
    double gate_r = 0.0;                       // the ring's widest radius, else |pos|
};

static const std::vector<MapStationMark> &collectMapStations(TerrainBody *focus) {
    static thread_local std::vector<MapStationMark> marks;
    marks.clear();
    if(!focus || !focus->frame) { return marks; }
    for(const StaticBuilding *b : focus->pads) {
        if(!b || !b->driven()) { continue; }   // surface pads: the Surface Map's job
        Frame *ef = b->poseFrame();            // orbital: inertial node; air: spin frame
        if(!ef) { continue; }
        MapStationMark m;
        m.b = b;
        m.pos = ef->GetOrientRelTo(focus->frame) * b->posePos
              + ef->GetPositionRelTo(focus->frame);
        m.gate_r = glm::length(m.pos);
        m.conic = nullptr;
        /* orbMu because it is the mu tickPose integrates the pose with: the ring
           and the pose cannot be divided between two bodies. */
        if(b->orbital && b->orbMu > 0.0) {
            /* Checked rather than asserted: this sits on a per-frame draw path with
               no NDEBUG build, and losing one ring beats aborting mid-pan. */
            if(ef == focus->frame->getNonRotFrame()) {
                const glm::dvec3 epos = ef->GetOrientRelTo(focus->frame) * b->epochPos
                                      + ef->GetPositionRelTo(focus->frame);
                const glm::dvec3 evel = ef->GetOrientRelTo(focus->frame) * b->epochVel;
                OrbitSampleCache &cache = orbit_caches[(const void *)b];
                m.conic = &cache.sample(epos, evel, b->orbMu, 64);
                if(!m.conic->empty()) { m.peri_r = glm::length((*m.conic)[0]); }
                /* Gate on the ring's widest radius, not the mark's current r: an
                   eccentric station's ring is apoapsis wide even at periapsis. */
                if(cache.apoapsis_r > 0.0) { m.gate_r = cache.apoapsis_r; }
            }
        }
        marks.push_back(m);
    }
    return marks;
}

// Call after labels.flushDiscs(): these are markers, so they sit above the body discs.
static void drawMapStations(Game &g, TerrainBody *focus, const OrbitMap &map,
                            ImDrawList *dl, const MapViewRect &view, double map_scale,
                            MapLabelPass &labels) {
    const ImU32 col = ImGui::GetColorU32(kStationRgba);
    int marked = 0;
    for(const MapStationMark &m : collectMapStations(focus)) {
        /* One size gate for the ring AND the dot: at system zoom the 64 points
           smear a hairline over the disc, and an ungated dot lands inside the
           focus disc and its name gets dropped -- unexplained cyan specks. */
        if(m.gate_r / map_scale < 4.0f) { continue; }
        ++marked;
        if(m.conic) {
            map.drawOrbit(dl, *m.conic, col, 1.0f);
        }
        const ImVec2 px = map.px(m.pos);
        if(!view.contains(px.x, px.y, 3.0f)) { continue; }
        dl->AddCircleFilled(px, 3.0f, col);
        labels.add(px, 3.0f, col, m.b->display_name.c_str(), kLabelStation);
    }
    /* Counted for --map-dump so a case can pin that a map WINDOW marks stations.
       Counts what passed the size gate, NOT what fit the viewport: pan and window
       size are the player's. */
    g.map.station_marks = marked;
    g.map.station_marks_frame = ImGui::GetFrameCount();
    g.map.station_marks_focus = focus;
}

// Sim-clock calendar formatting (fmt_cal_time / fmt_cal_compact /
// fmt_cal_duration) lives in calendar.h.

// Debris belts (JSON root "belts") as flat annuli, Tracking map only.
static const ImVec4 kBeltCols[] = {
    ImVec4(0.62f, 0.55f, 0.45f, 0.16f),
    ImVec4(0.55f, 0.63f, 0.75f, 0.12f),
};
constexpr size_t kBeltColsN = sizeof(kBeltCols) / sizeof(kBeltCols[0]);

// A FLAT ring in the star's equatorial plane, so it must be sampled in world
// space and projected -- OrbitMap::drawRing draws a screen-space circle, correct
// only for spheres.
static void drawDebrisBelts(Game &g, TerrainBody *focus, const OrbitMap &map,
                            ImDrawList *dl, const MapViewRect &view,
                            double map_scale) {
    if(g.sys.belts.empty()) { return; }
    TerrainBody *sun = g.sys.root;
    if(!sun || !sun->frame) { return; }
    const glm::dvec3 sun_f = sun->frame->GetPositionRelTo(focus->frame);
    // The belt plane's normal in the focus's inertial frame: the star's pole (#173).
    const glm::dvec3 n = sun->frame->spinAxisRelTo(focus->frame);
    // Any orthonormal pair spanning the belt plane.
    const glm::dvec3 ref = (std::abs(n.y) < 0.9) ? glm::dvec3(0.0, 1.0, 0.0)
                                                 : glm::dvec3(1.0, 0.0, 0.0);
    const glm::dvec3 u = glm::normalize(glm::cross(n, ref));
    const glm::dvec3 v = glm::cross(n, u);
    constexpr int N = 96;
    // Reused across bands and frames.
    thread_local std::vector<ImVec2> pi, po;
    pi.reserve(N); po.reserve(N);
    for(size_t bi = 0; bi < g.sys.belts.size(); bi++) {
        const BeltParams &band = g.sys.belts[bi];
        const ImVec4 &col = kBeltCols[bi % kBeltColsN];
        if((band.outer - band.inner) / map_scale < 1.0) { continue; }  // sub-pixel
        pi.clear(); po.clear();
        float l = 1e30f, t = 1e30f, r = -1e30f, b = -1e30f;
        for(int i = 0; i < N; i++) {
            const double a = 2.0 * std::numbers::pi * (double)i / (double)N;
            const glm::dvec3 dir = std::cos(a) * u + std::sin(a) * v;
            const glm::dvec2 qi = map.project(sun_f + band.inner * dir);
            const glm::dvec2 qo = map.project(sun_f + band.outer * dir);
            pi.push_back(ImVec2((float)qi.x, (float)qi.y));
            po.push_back(ImVec2((float)qo.x, (float)qo.y));
            // The outer loop's bbox bounds the whole annulus.
            l = std::min(l, (float)qo.x); r = std::max(r, (float)qo.x);
            t = std::min(t, (float)qo.y); b = std::max(b, (float)qo.y);
        }
        if(r < view.l || l > view.r || b < view.t || t > view.b) { continue; }
        // Quad list between the two projected loops: imgui has no annulus primitive,
        // and a mid-loop stroke would not foreshorten.
        const ImU32 fill = ImGui::GetColorU32(col);
        const ImVec2 uv(0.0f, 0.0f);
        dl->PrimReserve(6 * N, 6 * N);
        for(int i = 0; i < N; i++) {
            const int j = (i + 1) % N;
            dl->PrimVtx(pi[i], uv, fill);
            dl->PrimVtx(po[j], uv, fill);
            dl->PrimVtx(pi[j], uv, fill);
            dl->PrimVtx(pi[i], uv, fill);
            dl->PrimVtx(po[i], uv, fill);
            dl->PrimVtx(po[j], uv, fill);
        }
        ImVec4 rim = col;
        rim.w = std::min(1.0f, rim.w * 2.8f);
        const ImU32 rim_col = ImGui::GetColorU32(rim);
        dl->AddPolyline(pi.data(), N, rim_col, 1.0f, ImDrawFlags_Closed);
        dl->AddPolyline(po.data(), N, rim_col, 1.0f, ImDrawFlags_Closed);
    }
}

// --- Telemetry window ---
struct TeleSeriesDef { const char *name; const char *yaxis; };
static const TeleSeriesDef kSeries[8] = {
    {"specific orbital energy", "J/kg"},
    {"angular momentum", "m^2/s"},
    {"frame: events", "ms"},
    {"frame: logic", "ms"},
    {"frame: jobs", "ms"},
    {"frame: refresh", "ms"},
    {"frame: render", "ms"},
    {"frame: present", "ms"},
};
static const int kNumSeries = 8;

// Series 0-1 live on the active ship's view; 2-7 are Game's per-frame timings
// (#212).
static TimeSeries *telemetry_series(Game &g, int idx) {
    switch(idx) {
        case 0: return &g.hud.view.energy_series;
        case 1: return &g.hud.view.angmom_series;
        case 2: return &g.hud.perf_events;
        case 3: return &g.hud.perf_logic;
        case 4: return &g.hud.perf_jobs;
        case 5: return &g.hud.perf_refresh;
        case 6: return &g.hud.perf_render;
        case 7: return &g.hud.perf_present;
        default: return nullptr;
    }
}

// One grid cell: a full-width dropdown to pick the series, then the plot.
static void draw_telemetry_cell(Game &g, int idx) {
    const char *items[kNumSeries];
    for(int i = 0; i < kNumSeries; i++) { items[i] = kSeries[i].name; }
    ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x);
    /* All four cells use "##series": a bare --ui-click "##series" is ambiguous,
       cases must name the window (the harness rejects it). */
    uiCombo("##series", &g.hud.telemetry_sel[idx], items, kNumSeries);
    ImGui::PopItemWidth();

    const int sel = g.hud.telemetry_sel[idx];
    if(sel < 0 || sel >= kNumSeries) { return; }
    TimeSeries *s = telemetry_series(g, sel);
    if(s == nullptr || s->count < 2) {
        ImGui::TextDisabled("(no data)");
        return;
    }
    const int n = s->stage();
    ImPlot::SetNextAxesToFit();
    if(ImPlot::BeginPlot(kSeries[sel].name)) {
        ImPlot::SetupAxis(ImAxis_X1, "t (s)");
        ImPlot::SetupAxis(ImAxis_Y1, kSeries[sel].yaxis);
        ImPlot::PlotLine(kSeries[sel].name, s->t_arr(), s->v_arr(), n);
        ImPlot::EndPlot();
    }
}

/* g.hud.view is the state pass's snapshot; the imgui pass can switch ships
   mid-pass, so later windows would read another ship's snapshot -- or zeros,
   which sent the HUD to NaN (#235). Re-take on a stamp mismatch. */
static void syncShipView(Game &g) {
    if(g.ship != nullptr && g.hud.view.ship != g.ship) { updateShipView(g); }
}

/* Rough ascent price (#615): orbital speed plus ~1.7x of losses, measured on
   Moho. A veto, not a bill: it SHRINKS as the ask grows, so the window's SoI
   guard is what stops an absurd ask reading as affordable. Priced from the
   pad -- never shown over a ship already in orbit (#661). */
static double ascentDvNeed(const TerrainBody &b, double apo_asl) {
    return 1.7 * std::sqrt(b.mu / (b.seaLevelRadius() + std::max(apo_asl, 0.0)));
}

/* How far above the measured terrain an ask must sit to be armable (#614): the
   law flies a pitch schedule, not terrain-following. `surface.max_height` says
   nothing about pads, buildings, or where a pad's DECK lands (generated terrain
   sampled at the pad's dir, not surveyed). The margin stands in for all of it;
   test_buildings prints each shipped pad's deck as [padalt]. */
static constexpr double kGuidanceTerrainMargin = 500.0;

/* What the Guidance window can arm, in the order its "type" combo lists them
   (#612). Keep the enum and kGuidanceTypeItems in the same order -- imgui hands
   back an index into that string. Only Ascent has a law today. */
enum GuidanceType { kGuideAscent, kGuideDescent, kGuideTransfer };
static const char *kGuidanceTypeItems = "Ascent\0Descent\0Transfer\0";
/* Adding a law is a three-place edit (enum, item list, Go branch) and only the
   last fails to compile by itself; this catches the other two. */
static_assert(kGuideTransfer == 2, "add the new GuidanceType to kGuidanceTypeItems");

/* Rows every Guidance section reserves, in framed rows not pixels: the window
   content-fits, so a variable section would move the buttons under the player
   (#612). Rows not pixels because ui_scale and DPI grow rows -- a pixel reserve
   stops applying on a scaled display. */
static constexpr float kGuidanceSectionRows = 4.0f;

/* The Guidance window (#612). Drawn just after the Autopilot window that owns
   its checkbox: the layout anchors on that one. The combo picks what to arm
   NEXT (the flying law knows its own kind), and the fields edit ascent_ask,
   which a flying law does NOT read -- it holds its own copy. */
static void drawGuidanceWindow(Game &g) {
    drawWin(g, W_Guidance, [&] {
        AscentAsk &ask = g.ascent_ask;
        Vehicle *ship = g.ship;
        TerrainBody *b = ship->m_parent;

        int &type = g.guidance_type;
        uiCombo("type", &type, kGuidanceTypeItems);

        bool blocked = false;
        char v[32], w[32];
        const bool flying = g.ascent && g.ascent->active();
        auto refuse = [&](bool bad, const std::string &why) {
            if(!bad) { return; }
            blocked = true;
            /* Printed only when no mission flies: these fields are then the NEXT
               mission's settings, and a red line would read as a verdict on the
               flight in progress. */
            if(!flying) { ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.4f, 1.0f), "%s", why.c_str()); }
        };
        /* One mission at a time: all three types steer aim and throttle, so a
           second Go would fight the first (guidance.h). Gates Go only, never
           Cancel -- greying Cancel would leave no way to stop a mission. Drawn
           inside the padded section so arming does not move the buttons. */
        auto oneMission = [&] {
            if(!flying) { return; }
            blocked = true;
            ImGui::TextDisabled("one mission at a time -- Cancel it first");
        };
        /* One section at a time, each padded to the same row budget (#612). */
        auto section = [&](auto &&body) {
            const float want = kGuidanceSectionRows
                             * (ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.y);
            const float top = ImGui::GetCursorPosY();
            body();
            const float h = ImGui::GetCursorPosY() - top;
            if(h < want) { ImGui::Dummy(ImVec2(0.0f, want - h)); }
        };

        section([&] {
            if(type != kGuideAscent) {
                /* A section with no law yet greys Go and says so, rather than
                   showing fields that would do nothing (#612). */
                blocked = true;
                ImGui::TextDisabled(type == kGuideDescent
                    ? "no descent law yet: nothing lands from here"
                    : "the Target window plans transfers (Porkchop)");
                oneMission();   // still says so under a type with no law: Cancel is shared
                return;
            }
            /* Fields are in km (the player's scale); AscentAsk stays in metres --
               widgets read a local and write back. The format is load-bearing:
               InputScalar with no step buttons applies its buffer on ANY deactivation
               and scans "%lf", so "%.0f" would silently round the ask. */
            double peri_km = ask.peri_asl / 1000.0;
            double apo_km = ask.apo_asl / 1000.0;
            ImGui::PushItemWidth(96.0f);
            if(ImGui::InputDouble("PeA (km)", &peri_km, 0.0, 0.0, "%.1f")) {
                ask.peri_asl = peri_km * 1000.0;
            }
            ImGui::SameLine();
            if(ImGui::InputDouble("ApA (km)", &apo_km, 0.0, 0.0, "%.1f")) {
                ask.apo_asl = apo_km * 1000.0;
            }
            /* Whether a plane was asked is a checkbox, not a magic field value:
               inclination is 0..180 deg, so no value means "none" (#610). Off keeps
               the field drawn greyed so the frame does not change size. */
            ImGui::Checkbox("plane", &ask.ask_inc);
            ImGui::SameLine();
            ImGui::BeginDisabled(!ask.ask_inc);
            ImGui::InputDouble("Inc (deg)", &ask.inc_deg, 0.0, 0.0, "%.1f");
            ImGui::EndDisabled();
            ImGui::PopItemWidth();
            // InputDouble has no range of its own, and --ascent refuses an
            // inclination outside this one: the window must not say otherwise. glm
            // passes a NaN straight through, so the range refusal below still bites.
            ask.inc_deg = glm::clamp(ask.inc_deg, 0.0, 180.0);

            const bool in_sky = b != nullptr && b->frame != nullptr;
            /* #948: the staged plan, not getDeltaV() -- the same model the VAB's
               table runs. Two different "delta-v" figures for one hull told the
               player an ask was unaffordable by a figure they were not shown. */
            const double dv = ship->stagedDeltaV();
            const double need = in_sky ? ascentDvNeed(*b, ask.apo_asl) : 0.0;
            if(in_sky) {
                // The row is the readout; the pad-priced estimate is not shown
                // mid-flight, where it reads as a bill and is wrong. The estimate
                // still refuses: see the ask guards below (#661).
                snprintf(v, sizeof v, "%.0f", dv);
                ImGui::Text("delta-v: %s m/s", v);
            }
            /* The ask guards stand between a typed value and AscentLaw's ordering
               assert, which aborts in every build (no NDEBUG). InputDouble filters
               nothing: the buffer is scanned with %lf, which parses "nan" and
               "inf", so a typed word is a reachable state. */
            if(!in_sky) {
                refuse(true, "this ship is not inside a body's sky to fly from");
            } else {
                /* Every comparison here is written so a NaN fails CLOSED, and the
                   inclination field is range-tested as well as clamped. */
                refuse(!(ask.peri_asl > 0.0), "periapsis must be above the datum");
                refuse(!(ask.apo_asl >= ask.peri_asl),
                       "apoapsis must be at or above periapsis: the climb needs a ceiling");
                /* The ceiling the delta-v line can never supply: that estimate gets
                   CHEAPER as the ask grows. Past the SoI there is no mission to fly
                   -- the law steers inside one body's frame. */
                const double soi_asl = b->frame->soi - b->seaLevelRadius();
                refuse(!(ask.apo_asl < soi_asl),
                       "apoapsis is past this body's sky (SoI "
                       + std::string(fmt_dist(b->frame->soi, v, sizeof v))
                       + " from the centre)");
                const double floor_asl = (double)b->surface.max_height
                                       + kGuidanceTerrainMargin;
                refuse(ask.peri_asl < floor_asl,
                       "periapsis is in the terrain: highest terrain here is "
                       + std::string(fmt_dist((double)b->surface.max_height, v, sizeof v))
                       + ", so ask above " + std::string(fmt_dist(floor_asl, w, sizeof w)));
                refuse(dv < need, "not enough delta-v for this ask");
            }
            refuse(ask.ask_inc && !(ask.inc_deg >= 0.0 && ask.inc_deg <= 180.0),
                   "inclination is 0..180 deg");
            oneMission();
        });

        /* One pair of buttons for every type: they act on the mission, not the
           selection, so switching type cannot strand a flying mission. */
        ImGui::BeginDisabled(blocked);
        if(ImGui::Button("Go")) {
            switch(type) {
                case kGuideAscent:
                    g.armAscent(ship);
                    g.toast("Guidance: ascent armed on '%s'", ship->displayName().c_str());
                    break;
                default:
                    /* Go is greyed for every type without a law, so reaching here
                       means the grey-out and this switch have fallen out of step. */
                    assert(false);
                    break;
            }
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        /* Cancel means "give the hull back", so it is for a mission that still
           holds the hull. Greyed after a verdict: the law has already let go,
           and calling releaseAscent on a finished mission would close a throttle
           lever the player set themselves since. */
        ImGui::BeginDisabled(!(g.ascent && g.ascent->active()));
        if(ImGui::Button("Cancel")) {
            g.cancelAscent();
            g.toast("Guidance: ascent cancelled -- hand-flown");
        }
        ImGui::EndDisabled();

        /* What a mission is doing, in the same four rows whatever happens: the
           window sizes itself to its content when it first opens, so rows that
           come and go move the frame under the player (playtest note). Anything
           that does not apply prints '-'. */
        ImGui::Separator();
        auto num = [](char *buf, size_t n, const char *fmt, double x) -> const char * {
            snprintf(buf, n, fmt, x);
            return buf;
        };
        const AscentLaw *law = g.ascent ? &*g.ascent : nullptr;
        /* The law speaks for one hull, and it may not be the one being viewed
           (#610 review): the apsides are altitudes over ITS body's datum, so
           every number below is this-hull-or-dash. */
        const bool here = law != nullptr && g.ascent_ship == ship && b != nullptr;
        ImGui::Text("status: %s%s", law ? law->phaseName() : "-",
                    law && !here ? " (another ship)" : "");
        ImGui::Text("why: %s", law && law->why()[0] != '\0' ? law->why() : "-");
        /* After a verdict flyAscent stops stepping, so conic/pitch/node freeze at
           the verdict tick's numbers -- honest because the status row says so. */
        const bool have_el = here && law->conicOk();
        const OrbitElements el = have_el ? law->elements() : OrbitElements{};
        const double sea_r = b ? b->seaLevelRadius() : 0.0;
        ImGui::Text("PeA: %s   ApA: %s",
                    have_el ? fmt_dist(periapsisAsl(el, sea_r), v, sizeof v) : "-",
                    (have_el && el.traj == TrajectoryClass::Elliptic)
                        ? fmt_dist(apoapsisAsl(el, sea_r), w, sizeof w) : "-");
        ImGui::Text("pitch: %s   node: %s",
                    here ? num(v, sizeof v, "%.1f", law->pitch_deg()) : "-",
                    (here && law->node_r() > 0.0) ? fmt_dist(law->node_r(), w, sizeof w) : "-");
    });
}

/* Which way a wind row points: air velocity is GROUND-relative (#688), so "east"
   is the way the air crosses the ground, not the way a hull feels it. Octant names
   over a signed pair on purpose (#717): "east -32" makes the reader do a flip. */
static const char *windToward(double east, double north) {
    /* Calm, in the same decimal place every caller prints to: a wind of 0.04 m/s prints
       "0.0 m/s east", which is a zero wearing a direction the file never gave (#727). */
    if(std::hypot(east, north) < 0.05) { return "calm"; }
    static const char *const kNames[] = {"east", "north-east", "north", "north-west",
                                         "west", "south-west", "south", "south-east"};
    int oct = (int)std::llround(glm::degrees(std::atan2(north, east)) / 45.0);
    return kNames[((oct % 8) + 8) % 8];
}

/* What KIND of ground a site row names (#1282): the RUNWAY flag decides whether a
   spawned hull can roll off the deck, and a bare name does not say. nullptr for
   driven sites (they read as themselves). Display text ONLY -- row identity stays
   the plain display_name that selectors and saves match on. */
static const char *siteKindTag(const StaticBuilding &p) {
    if(p.driven()) { return nullptr; }
    return p.isRunway() ? "runway" : "pad";
}

static std::string siteRowLabel(const StaticBuilding &p) {
    const char *tag = siteKindTag(p);
    if(tag == nullptr) { return p.display_name; }
    return std::string("[") + tag + "] " + p.display_name;
}

// The flight windows below assume an active vessel: ui_remove_vehicle refuses
// the last.
void drawUIReadouts(Game &g) {
    // The window bodies' locals alias Game members.
    TransferPlanner &planner = g.xferPlanner;
    Vehicle *ship = g.ship;
    System &sys = g.sys;
    std::vector<Vehicle *> &vehicles = g.vehicles;
    GameArgs &args = g.args;
    Camera *camera = g.camera;
    int &time_accel = g.time_accel;
    int &cam_speed = g.cam_speed;
    double &time = g.time;
    int &ui_style = g.ui_style;
    float &window_rounding = g.window_rounding;
    float &ui_alpha = g.ui_alpha;
    float &ui_scale = g.ui_scale;
    float &sfx_volume = g.sfx_volume;
    float &music_volume = g.music_volume;
    // The DPI slider edits this; "Apply DPI" commits it to ui_scale. It is
    // seeded from ui_scale every time the Settings window opens (see below), so
    // the draft can never be a number the game is not running (#116).
    static float dpi_pending = 1.0f;
    // The Settings window writes these; the 3D pass (render.cpp) reads.
    bool &physics_debug_drawing = g.physics_debug_drawing;
    bool &world_drawing = g.world_drawing;
    bool &draw_starfield = g.draw_starfield;
    bool &draw_ref_circles = g.draw_ref_circles;
    bool &draw_orbit_plane = g.draw_orbit_plane;
    float &sky_dim = g.sky_dim;
    float &sky_dim_cone = g.sky_dim_cone;
    // The Settings window writes these; tick.cpp reads.
    bool &flip_pitch = g.flip_pitch;
    bool &flip_yaw = g.flip_yaw;
    bool &flip_roll = g.flip_roll;

    // The per-frame state the 3D pass computed (render.cpp).
    syncShipView(g);
    ShipView &view = g.hud.view;
    glm::dvec3 &pos = view.pos;
    /* The conic's velocity in this frame: the DEBUG window prints it beside the
       orbital speed and energy, all three of which come from the same state. In
       the rotating surface frame view.vel is the ground-relative one and matches
       none of them. */
    glm::dvec3 &marker_vel = view.marker_vel;
    OrbitElements &o = view.o;
    double &distance = view.distance;
    double &speed = view.speed;
    glm::dvec3 &surf_vel = view.surf_vel;
    glm::dvec3 &facing_dir = view.facing_dir;
    glm::dvec3 &vel_dir = view.vel_dir;
    double &ver_speed = view.ver_speed;
    double &hor_speed2 = view.hor_speed2;
    double &latitude = view.latitude;
    double &longitude = view.longitude;
    double &pitch = view.pitch;
    double &roll = view.roll;
    double &yaw = view.heading;

    // The transfer planner's state (the TARGET window's readouts + inputs).
    std::vector<TransferPlanner::XferTarget> &xferTargets = planner.xferTargets;
    /* The selected row, resolved on demand. The list is rebuilt every refresh,
       so a row number kept here would be this frame's address at best and
       another vessel's row at worst (#392). */
    auto xferTarget = [&] { return planner.target(); };
    bool &xfer_compute = planner.xfer_compute;
    bool &xfer_auto = planner.xfer_auto;
    float &xfer_tof_log = planner.xfer_tof_log;
    auto &xfer = planner.xfer;
    auto &pc = planner.pc;   // the porkchop grid (Porkchop window)

    /* Top bar: one fixed window, re-placed every frame to track the viewport.
       Row 1 orbital/surface by kSurfaceModeAlt; row 2 the clock. */
    drawWin(g, W_Hud, [&] {
        if(ship) {
            const double asl = distance - ship->m_parent->seaLevelRadius();
            const bool surface_mode = ship->frame->isRotFrame()
                                   && asl < kSurfaceModeAlt;
            // AGL is a full-detail terrain sample: ask only in the mode that shows it.
            const double alt = surface_mode
                ? distance
                  - (double)ship->m_parent->GetTerrainHeight(glm::normalize(pos))
                : asl;
            const double spd = surface_mode ? glm::length(surf_vel) : speed;
            ImGui::PushFont(g.bigger);
            // fmt_dist, not a fixed unit: at Oort distances a meter count is 16 digits wide.
            char spd_s[32], alt_s[32];
            // uiText, not Text: the strip these rows make is what a layout case has to
            // weigh another window against, and a Text row is invisible to --ui-list.
            uiText("%s/s   %s", fmt_dist(spd, spd_s, sizeof spd_s),
                   fmt_dist(alt, alt_s, sizeof alt_s));
            ImGui::PopFont();
        }
        if(sys.home) {
            char line[64];
            if(fmt_cal_time(sys.home->cal, time, line, sizeof line)) {
                ImGui::SetCursorPosX((ImGui::GetWindowWidth()
                    - ImGui::CalcTextSize(line).x) * 0.5f);
                uiText("%s", line);
            }
        }
    });

    /* Window list: straight from the uiwins.cpp table, so it can never offer a
       toggle for a window not drawn here. inList=false entries are toggled from
       their parent; Root/Chrome are not rows. */
    drawWin(g, W_Windows, [&] {
        ImGui::Spacing();
        const WinSet &set = curScene(g).wins;
        for(size_t i = 0; i < set.n; i++) {
            const Win w = set.ids[i];
            const WinDef &wd = kWins[w];
            if(!wd.inList) { continue; }
            bool open = winOpen(w);
            if(ImGui::Checkbox(wd.label, &open)) {
                setWinOpen(w, open);
            }
        }
    });

    // Settings: the render/physics debug toggles.
    drawWin(g, W_Settings, [&] {
        /* Seeded per window visit, not once: loading ui_scale 2.0 must open the
           slider at 2.00x with "Apply DPI" greyed, not offer to write 1.0 over
           the saved setting (#116). */
        if(ImGui::IsWindowAppearing()) { dpi_pending = ui_scale; }
        {
            static const char *const mode_names[] =
                {"windowed", "borderless", "fullscreen", "exclusive"};
            /* displayModes() mallocs, dedups (O(n^2)) and sorts the whole array: refresh at
               ~1 Hz while the window is open, not per frame. */
            static const double kModeRefreshSec = 1.0;
            static double nextModeRefresh = 0.0;
            static std::vector<Resolution> modes;
            static int cur_refresh = 0;
            static std::string items;
            auto refreshModes = [&] {
                nextModeRefresh = ImGui::GetTime() + kModeRefreshSec;
                modes = g.display.displayModes();
                cur_refresh = g.display.currentRefresh();
                items.clear();
                char buf[48];
                for(size_t i = 0; i < modes.size(); i++) {
                    // The Hz tells same-WxH entries apart (0 = unknown, omit it).
                    snprintf(buf, sizeof(buf),
                             modes[i].refresh > 0 ? "%dx%d @ %dHz" : "%dx%d",
                             modes[i].width, modes[i].height,
                             modes[i].refresh);
                    items += buf;
                    items += '\0';
                }
                items += '\0';
            };
            int wm = (int)args.window_mode;
            if(uiCombo("Window mode", &wm,
                            "windowed\0borderless\0fullscreen\0exclusive\0")) {
                args.window_mode = static_cast<WindowMode>(wm);
                g.display.setWindowMode(args.window_mode,
                                        args.screen_width, args.screen_height);
                g.toast("Window mode: %s", mode_names[wm]);
            }
            if(ImGui::GetTime() >= nextModeRefresh) {
                refreshModes();
            }
            // Exact WxH match, preferring the refresh closest to the display's current,
            // else nearest WxH.
            if(!modes.empty()) {
                int sel_exact = -1, best_exact = INT_MAX;
                int sel_any = 0, best_any = INT_MAX;
                for(size_t i = 0; i < modes.size(); i++) {
                    const int size_d =
                        std::abs(modes[i].width - args.screen_width)
                        + std::abs(modes[i].height - args.screen_height);
                    if(size_d == 0) {
                        const int rr =
                            std::abs(modes[i].refresh - cur_refresh);
                        if(rr < best_exact) { best_exact = rr; sel_exact = (int)i; }
                    } else if(size_d < best_any) {
                        best_any = size_d;
                        sel_any = (int)i;
                    }
                }
                int sel = (sel_exact >= 0) ? sel_exact : sel_any;
                const bool native_fs =
                    (args.window_mode == WindowMode::Fullscreen);
                ImGui::BeginDisabled(native_fs);
                if(uiCombo("Display mode", &sel, items.c_str())) {
                    args.screen_width = modes[sel].width;
                    args.screen_height = modes[sel].height;
                    if(!native_fs) {
                        g.display.setWindowMode(args.window_mode,
                                                args.screen_width,
                                                args.screen_height);
                    }
                }
                ImGui::EndDisabled();
            }
            if(args.window_mode == WindowMode::Fullscreen) {
                ImGui::TextDisabled("(fullscreen: the display's native "
                                    "resolution)");
            }
            // MSAA belongs to the scene target, not the window's visual, so
            // this rebuilds that target and takes effect on the next frame.
            {
                static const int aa_values[] = {0, 2, 4, 8};
                static const char *const aa_names[] = {"none", "2x", "4x",
                                                       "8x"};
                const int n_aa = 4;
                int sel = 0, best = INT_MAX;
                for(int i = 0; i < n_aa; i++) {
                    const int d = std::abs(aa_values[i] - args.msaa_samples);
                    if(d < best) { best = d; sel = i; }
                }
                // Split literals: in C, "\02" is the OCTAL escape for 0x02, not a
                // null + '2' -- one literal would list 2x/4x as missing-glyph boxes.
                if(uiCombo("Antialiasing", &sel,
                                "none\0" "2x\0" "4x\0" "8x\0")) {
                    args.msaa_samples = aa_values[sel];
                    g.display.setMsaaSamples(args.msaa_samples);
                    // Report the grant, not the request: a driver that clamps
                    // 8x to 4x (or refuses the multisampled float depth) would
                    // otherwise leave the menu claiming something is on.
                    const int granted = g.display.grantedMsaaSamples();
                    if(granted == args.msaa_samples) {
                        g.toast("Antialiasing: %s", aa_names[sel]);
                    } else {
                        g.toast("Antialiasing: %s (%dx granted)",
                                aa_names[sel], granted);
                    }
                }
            }
            ImGui::Separator();
        }
        ImGui::Checkbox("Physics debug draw", &physics_debug_drawing);
        ImGui::Checkbox("World draw", &world_drawing);
        ImGui::Checkbox("Starfield", &draw_starfield);
        ImGui::Checkbox("Reference circles", &draw_ref_circles);
        // render.cpp drawOrbitPlane: the orbit plane (cyan), the orbit map's
        // reference plane (yellow) and a tick where they cross (white), so Inc
        // reads as an angle and the plane-change burn direction is on screen.
        // F3 (Slot::ToggleOrbitPlane) mirrors this from anywhere, mid-burn.
        ImGui::Checkbox("Orbital plane", &draw_orbit_plane);
        // Prototype (render.cpp skyGain): how far stars fade while the sun is in view
        // and the camera is in sunlight.
        ImGui::SliderFloat("Sky dim", &sky_dim, 0.0f, 1.0f, "%.2f");
        // Half-angle of the "sun in view" cone (same units as --sky-dim-cone).
        ImGui::SliderFloat("Sky dim cone", &sky_dim_cone, 1.0f, 179.0f, "%.0f");
        // Post-processing: one checkbox per effect (the passes run in this order),
        // plus a slider per parameter.
        ImGui::Separator();
        ImGui::Text("Post-processing");
        for(const std::string &fx : PostFX::Available()) {
            const char *label = fx.c_str();
            if(fx == "crt") label = "CRT (retro tube)";
            else if(fx == "grain") label = "Film grain";
            else if(fx == "cas") label = "CAS sharpen";
            else if(fx == "color") {
                label = "Color (gamma, brightness, black level, saturation)";
            }
            bool on = g.postfx->IsEnabled(fx);
            if(ImGui::Checkbox(label, &on)) {
                g.postfx->SetEnabled(fx, on);
            }
            if(!on) { continue; }
            const std::vector<FXParam> params = PostFX::Params(fx);
            if(params.empty()) { continue; }
            for(const FXParam &p : params) {
                // Underscored uniform name -> natural-language label.
                char label[64];
                snprintf(label, sizeof(label), "%s", p.name);
                for(char *c = label; *c; c++) { if(*c == '_') *c = ' '; }
                float v = g.postfx->GetParam(fx, p.name);
                if(ImGui::SliderFloat(label, &v, p.min, p.max, "%.2f")) {
                    g.postfx->SetParam(fx, p.name, v);
                }
            }
        }
        // Audio: master levels apply live and persist with "Save"; a no-op while
        // audio is disabled.
        ImGui::Separator();
        ImGui::Text("Audio");
        if(ImGui::SliderFloat("SFX volume", &sfx_volume, 0.0f, 1.0f, "%.2f")) {
            g.audio.setSfxVolume(sfx_volume);
        }
        if(ImGui::SliderFloat("Music volume", &music_volume, 0.0f, 1.0f,
                             "%.2f")) {
            g.audio.setMusicVolume(music_volume);
        }
        if(uiCombo("UI style", &ui_style, "Dark\0Light\0Classic\0")) {
            g.apply_ui_style();
        }
        if(ImGui::SliderFloat("Window rounding", &window_rounding,
                             0.0f, 50.0f, "%.0f")) {
            g.apply_ui_style();
        }
        if(ImGui::SliderFloat("Window opacity", &ui_alpha,
                             0.2f, 1.0f, "%.2f")) {
            g.apply_ui_style();
        }
        // Applying live while dragging would move this window out from under the cursor.
        ImGui::SliderFloat("DPI scale", &dpi_pending, 0.5f, 3.0f, "%.2fx");
        ImGui::BeginDisabled(dpi_pending == ui_scale);
        if(ImGui::Button("Apply DPI")) {
            ui_scale = dpi_pending;
            g.apply_ui_style();
            // TODO(dpi): windows don't re-fit / re-place at the new scale. A relayout attempt
            // refit them, but the first pass used the PREVIOUS size's font advances; suspect the
            // imgui 1.92 per-size font bakes (ImFont::GetFontBaked).
        }
        ImGui::EndDisabled();
        if(ImGui::SliderFloat("FOV", &args.camFovDeg, 10.0f, 120.0f, "%.0f°")) {
            const float f = (float)glm::radians(args.camFovDeg);
            camera->setFov(f);
        }
        // #1069: this slider is the PERSISTED figure; in flight the wheel only
        // nudges the frustum for that flight (scene.cpp flightExit restores it).
        ImGui::TextDisabled("In flight: scroll (free/first cam) or Alt+scroll nudges FOV\nfor that flight only; leaving Flight restores this. (Alt\nalso drops RCS authority to a third while it is\nheld, #1164 -- the keys keep working, gentler.)");
        // Terrain LOD: a patch subdivides while it projects wider than args.terrain_px
        // [real screen px]. The budget is per patch, so a low value explodes the
        // patch count and the async builder never reaches max_depth -- where the
        // collision meshes live (terrain.cpp).
        {
            constexpr int terrain_px_table[] = { 1024, 512, 256, 128 };
            constexpr int nlevels = 4;
            static_assert(terrain_px_table[0] <= kTerrainPxMax
                          && terrain_px_table[nlevels - 1] >= kTerrainPxMin,
                          "Settings terrain ladder outside the --terrain-px range");
            int terrain_level = 0, best = -1;
            for (int i = 0; i < nlevels; i++) {
                const int d = std::abs(args.terrain_px - terrain_px_table[i]);
                if (best < 0 || d < best) { best = d; terrain_level = i; }
            }
            if(ImGui::SliderInt("Terrain detail", &terrain_level, 0, nlevels - 1)) {
                args.terrain_px = terrain_px_table[terrain_level];
            }
        }
        // Camera shake: the chase cam rumbles with the crew's felt acceleration
        // (thrust + aero over mass, gravity excluded).
        ImGui::SliderFloat("Camera shake", &args.cam_shake,
                           0.0f, 3.0f, "%.1fx");
        // Controls: invert a manual attitude axis away from the default (see tick.cpp).
        ImGui::Separator();
        ImGui::Text("Controls");
        /* Who gets an axis when a held key and a latched autopilot law both ask
           for it (#421); applies to every ship. The item order IS the enum order
           (sas_policy.h asserts). No key names in labels: the Controls window
           prints every binding, so a label here is a second place to keep true. */
        int sas = (int)g.sas_policy;
        // uiCombo, not ImGui::Combo: imgui never reports a combo's label to the
        // test-engine hooks, so a raw one has no name in the click registry and
        // --ui-click cannot reach it (uiinput.cpp).
        if(uiCombo("SAS mode", &sas,
                   "Steering owns the axis\0SAS keeps its ask\0")) {
            g.sas_policy = (sas == SasKeepsAsk) ? SasKeepsAsk : SasStickOwnsAxis;
        }
        ImGui::Checkbox("Flip pitch", &flip_pitch);
        ImGui::Checkbox("Flip yaw", &flip_yaw);
        ImGui::Checkbox("Flip roll", &flip_roll);
        ImGui::Spacing();
        if(ImGui::Button("Save settings", ImVec2(240.0f, 0.0f))) {
            if(g.save_settings()) {
                g.toast("Settings saved (settings.json)");
            } else {
                g.toast("Could not write settings.json");
            }
        }
        if(ImGui::Button("Back", ImVec2(240.0f, 0.0f))) {
            setWinOpen(W_Settings, false);
        }
    });

    // Target selection + transfer planner: parent->child transfers (with
    // capture) and same-body intercepts. The solution is computed in the 3D
    // pass, so this window is readout + inputs only.
    drawWin(g, W_Target, [&] {
        if(xferTargets.empty()) {
            ImGui::Text("No transfer targets: no child bodies, stations or ships here.");
            return;
        }
        const TransferPlanner::XferTarget *sel = xferTarget();
        const char *cur = (sel != nullptr) ? sel->name : "none";
        /* HeightLarge, not the default: imgui's regular combo popup is eight rows
           tall and the target list is bodies + vessels + every building, so the
           default silently hides the bottom -- stations sort last (#1275). */
        if(uiBeginCombo("Target", cur, ImGuiComboFlags_HeightLarge)) {
            // "none" is a real entry so the target can be cleared from here.
            if(ImGui::Selectable("none", sel == nullptr)) {
                planner.selectTarget(std::string(), TargetKind::body);
            }
            for(int i = 0; i < (int)xferTargets.size(); i++) {
                // PushID: a body, a vessel and a station can share a name, and
                // imgui needs an id or the second row steals the first's.
                ImGui::PushID(i);
                /* A GROUND row says what kind of place it is (#1282) -- the same tag the
                   VAB picker and the surface map use, so one vocabulary covers "which of
                   these is a strip" wherever the player asks. The name the planner matches
                   on stays undecorated. */
                std::string ground;
                if(xferTargets[i].site != nullptr) {
                    ground = siteRowLabel(*xferTargets[i].site);
                }
                if(ImGui::Selectable(ground.empty() ? xferTargets[i].name
                                                    : ground.c_str(),
                                     planner.isTarget(xferTargets[i]))) {
                    // Identity AND kind: a body, a vessel and a station can
                    // share a name.
                    planner.selectTarget(xferTargets[i].name,
                                         xferTargets[i].kind());
                }
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        /* Four checkboxes, one row, in the order they act (#1253). Docking/HSI/
           Porkchop read this window's selection, so their toggles live here:
           one home for a switch. They re-read winOpen/setWinOpen every frame,
           so a checkbox can never disagree with its window. */
        /* A target is worth selecting even with no plan: its orbit is on the
           map. Off means nothing solves, so the HUD burn marker, the map arc
           and everything below go quiet together. Turning it off drops an armed
           porkchop plan -- the countdown needs a live solution; "Send best"
           turns planning back on. It rides above the "no target yet" return
           because it is a mode. */
        if(ImGui::Checkbox("Compute transfer", &xfer_compute) && !xfer_compute) {
            planner.clearPorkchopPlan();
        }
        ImGui::SameLine();
        bool pc_open = winOpen(W_Porkchop);
        if(ImGui::Checkbox("Porkchop", &pc_open)) {
            setWinOpen(W_Porkchop, pc_open);
        }
        ImGui::SameLine();
        bool dock_open = winOpen(W_Dock);
        if(ImGui::Checkbox("Docking", &dock_open)) {
            setWinOpen(W_Dock, dock_open);
        }
        ImGui::SameLine();
        bool hsi_open = winOpen(W_Hsi);
        if(ImGui::Checkbox("HSI", &hsi_open)) {
            setWinOpen(W_Hsi, hsi_open);
        }
        /* Re-resolved rather than reusing `sel`: the combo above may have just
           changed the selection, and the row it names is this frame's. */
        const TransferPlanner::XferTarget *t = xferTarget();
        if(t == nullptr) { return; }
        /* A GROUND row (#1243) is picked to be flown AT, not planned to, and its
           answer does not depend on the Compute transfer box. What a ground row
           is for is drawn in the HSI window. */
        if(!t->plannable()) { return; }
        if(!xfer_compute) {
            /* Not a bare return: the window must say WHY there is no plan, and
               uiTextDisabled lets a case assert the reason (#601). */
            uiTextDisabled("no plan: turn on Compute transfer above");
            return;
        }
        /* Only a BODY has a capture leg. A vessel and an orbital station are
           both state pairs about the focus body, so the plan ends at a
           rendezvous with no second burn (#873). */
        const bool can_capture = t->body != nullptr;
        if(!can_capture) {
            ImGui::TextDisabled("%s target: intercept only, no capture burn",
                                t->station != nullptr ? "station" : "ship");
        }
        // A porkchop "Send best" plan: count down to the departure instant.
        if(planner.xfer_from_porkchop && planner.xfer_t_dep > 0.0) {
            ImGui::Separator();
            const double tleft = planner.xfer_t_dep - time;
            if(tleft > 0.0) {
                ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f),
                                   "departure in: %.0f s", tleft);
            } else {
                ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.45f, 1.0f),
                                   "DEPARTURE NOW -- burn");
            }
            if(sys.home) {
                char dt[64];
                if(fmt_cal_time(sys.home->cal, planner.xfer_t_dep,
                                dt, sizeof dt)) {
                    ImGui::Text("departure:    %s", dt);
                }
            }
            if(ImGui::Button("Clear plan")) {
                planner.clearPorkchopPlan();
            }
            ImGui::Separator();
        }
        if(ImGui::Checkbox("Auto ToF (min dv)", &xfer_auto) && !xfer_auto
           && xfer.valid) {
            // Seed manual mode from what auto just recommended; the stored
            // default (1 h) solves for no planet.
            xfer_tof_log = (float)std::log10(xfer.sol.tof);
        }
        if(!xfer_auto) {
            // The human ToF rides on the slider row: the solution block below
            // already prints a ToF line; a second row read as two answers.
            /* The band is the target's own ToF range and must NOT follow the
               current value: imgui maps the pointer to an absolute fraction of
               the band every held frame, so a band whose end IS the value decays
               toward the floor while held. Ceiling is transferplanner.h's own. */
            ImGui::PushItemWidth(150.0f);
            ImGui::SliderFloat("log10(ToF s)", &xfer_tof_log,
                               1.7782f,   // log10(60 s)
                               (float)std::log10(planner.xfer_tof_ceiling()),
                               "%.2f");
            ImGui::SameLine();
            char tof_s[40];
            ImGui::TextDisabled("%s", fmt_time(std::pow(10.0, xfer_tof_log),
                                               tof_s, sizeof tof_s));
            ImGui::PopItemWidth();
        }
        /* Pair on the target's IDENTITY, not on valid alone: xfer.valid outlives
           a combo change by a frame, and skipping this shows the old target's
           numbers under the new label (#405). The SUBJECT is half of the
           identity too (#809) -- a plan is a pair of states. */
        if(!xfer.valid || xfer.target != planner.xfer_sel || xfer.subject != g.ship) {
            ImGui::Text("No transfer solution for this target / ToF.");
            return;
        }
        const TransferSolution &sol = xfer.sol;
        char dist_s[32], time_s[40];
        ImGui::Text("dv depart:  %08.1f m/s", sol.dv_departure);
        if(can_capture) {
            /* sol.r_cap is a capture periapsis RADIUS, so the readout subtracts
               the TARGET's sea level (#405). Body-only: a station has no sea
               level and no capture shell. */
            assert(t->body != nullptr && sol.r_cap > 0.0);
            ImGui::Text("dv capture: %08.1f m/s @ %s", sol.dv_capture,
                        fmt_dist(sol.r_cap - t->body->seaLevelRadius(),
                                 dist_s, sizeof dist_s));
            if(sol.capture_orbit_period > 0.0) {
                ImGui::Text("capture P:  %s",
                            fmt_time(sol.capture_orbit_period, time_s, sizeof time_s));
            }
        }
        ImGui::Text("total dv:   %08.1f m/s", sol.total_dv);
        // The revolution count rides on the ToF line because that is the
        // number it explains: a ToF that looks absurd next to the target's
        // own orbit is a phasing leg, not a bug (#136).
        ImGui::Text("ToF:        %s (revolutions: %d)",
                    fmt_time(sol.tof, time_s, sizeof time_s), sol.revolutions);
        ImGui::Text("v_inf:      %08.1f m/s", sol.v_inf);
        if(sol.transfer_semi_major > 0.0) {
            ImGui::Text("transfer:   ellipse  a=%.6g m  e=%.3f",
                        sol.transfer_semi_major, sol.transfer_ecc);
        } else if(sol.transfer_semi_major < 0.0) {
            ImGui::Text("transfer:   hyperbolic  a=%.6g m  e=%.3f",
                        sol.transfer_semi_major, sol.transfer_ecc);
        } else {
            ImGui::Text("transfer:   parabolic  e=%.3f",
                        sol.transfer_ecc);
        }
    });

    /* Porkchop plot: the 2-D launch-window map (total dv over departure delay x time
       of flight), computed on demand and cached. */
    drawWin(g, W_Porkchop, [&] {
        if(xferTargets.empty()) {
            ImGui::Text("No transfer targets: no child bodies, stations or ships here.");
            return;
        }
        const TransferPlanner::XferTarget *t = xferTarget();
        if(t == nullptr) {
            ImGui::Text("Select a target body, station or ship (Target window).");
            return;
        }
        const char *tn = t->name;

        // The grid sweep runs on the background worker (g.jobs), so this is a one-shot
        // button, not a per-frame re-sweep.
        const bool pc_busy = planner.pc_in_flight > 0;
        if(pc_busy) { ImGui::BeginDisabled(); }
        if(ImGui::Button("Compute  (P)")) {
            planner.porkchopCompute();
        }
        if(pc_busy) { ImGui::EndDisabled(); }
        ImGui::SameLine();
        ImGui::Text("target: %s", tn);
        if(pc_busy) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f),
                               "   sweeping ...");
        }
        // The grid ON SCREEN, not the configured size: --porkchop-bench leaves the largest
        // swept grid live, so the two can disagree.
        ImGui::TextDisabled("grid %d x %d   (size: --porkchop-n / --porkchop-bench)",
                            pc.valid ? pc.n_dep : g.args.porkchop_n,
                            pc.valid ? pc.n_tof : g.args.porkchop_n);
        if(pc_busy) {
            ImGui::TextDisabled("(the last grid stays shown until the new one "
                                "lands)");
        }

        // Axis ranges. Off = auto; on = sliders whose ends scale with the target
        // (a fixed ceiling cannot express a Mars window). No readout here: the
        // x:/y: lines under the plot already give the range actually swept.
        const double period = planner.pc_period > 0.0 ? planner.pc_period : 86400.0;
        // 3x the auto end, floored at a week: a moon's three periods are hours,
        // too short for the slider to be usable.
        const float dep_max = (float)std::max(3.0 * period, 604800.0);
        // The same ceiling the Target window's manual ToF slider offers, so a cell
        // inside these sliders is always a cell that slider can display.
        const float tof_max = (float)planner.xfer_tof_ceiling();
        if(ImGui::Checkbox("Departure range", &planner.pcCustomDep)
           && planner.pcCustomDep) {
            // Just enabled: start from what the last sweep actually used.
            planner.pcDepLo = pc.valid ? (float)pc.t_dep_lo : 0.0f;
            planner.pcDepHi = pc.valid ? (float)pc.t_dep_hi : (float)period;
        }
        if(planner.pcCustomDep) {
            // The slider prints the raw seconds (drag with it, ctrl+click to
            // type); the human time goes beside it, since 1.8e+08 s means
            // nothing to anyone planning a launch.
            ImGui::PushItemWidth(150.0f);
            ImGui::SliderFloat("start (dep)", &planner.pcDepLo, 0.0f,
                               dep_max, "%.3g s");
            ImGui::SameLine();
            { char b[40]; ImGui::TextDisabled("%s", fmt_time(planner.pcDepLo, b, sizeof b)); }
            ImGui::SliderFloat("end (dep)", &planner.pcDepHi, 0.0f,
                               dep_max, "%.3g s");
            ImGui::SameLine();
            { char b[40]; ImGui::TextDisabled("%s", fmt_time(planner.pcDepHi, b, sizeof b)); }
            ImGui::PopItemWidth();
        }
        if(ImGui::Checkbox("ToF range", &planner.pcCustomTof)
           && planner.pcCustomTof) {
            // Just enabled: start from what the last sweep actually used.
            planner.pcTofLo = pc.valid ? (float)pc.tof_lo : 60.0f;
            planner.pcTofHi = pc.valid ? (float)pc.tof_hi : (float)(3.0 * period);
        }
        if(planner.pcCustomTof) {
            ImGui::PushItemWidth(150.0f);
            ImGui::SliderFloat("start (ToF)", &planner.pcTofLo, 60.0f,
                               tof_max, "%.3g s");
            ImGui::SameLine();
            { char b[40]; ImGui::TextDisabled("%s", fmt_time(planner.pcTofLo, b, sizeof b)); }
            ImGui::SliderFloat("end (ToF)", &planner.pcTofHi, 60.0f,
                               tof_max, "%.3g s");
            ImGui::SameLine();
            { char b[40]; ImGui::TextDisabled("%s", fmt_time(planner.pcTofHi, b, sizeof b)); }
            ImGui::PopItemWidth();
        }
        if(planner.pcCustomDep || planner.pcCustomTof) {
            ImGui::TextDisabled("(press Compute / P to re-sweep)");
        }

        if(!pc.valid) {
            if(pc_busy) {
                // A sweep is in flight: show the working state, not "no window".
                ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f),
                                   "Sweeping the grid ...");
                ImGui::TextDisabled("The result appears here when it lands.");
            } else {
                ImGui::Text("No launch window in the swept range for this target.");
                ImGui::TextDisabled("Press Compute (or P) to sweep the grid.");
            }
            return;
        }

        // The best cell (argmin over the valid cells).
        char pc_t[40];
        ImGui::Text("min dv:      %08.1f m/s", pc.dv_min);
        ImGui::Text("depart in:   %s", fmt_time(pc.t_dep_min, pc_t, sizeof pc_t));
        ImGui::Text("time of flt: %s", fmt_time(pc.tof_min, pc_t, sizeof pc_t));
        // Send the best cell to the Target planner: pin the ToF and record the ABSOLUTE
        // departure time. Disabled during a sweep: pc is then the PREVIOUS grid.
        if(pc_busy) { ImGui::BeginDisabled(); }
        if(ImGui::Button("Send best to Target")) {
            // Remember the user's ToF mode so "Clear plan" restores it.
            planner.xfer_prev_auto = planner.xfer_auto;
            planner.xfer_prev_tof_log = planner.xfer_tof_log;
            planner.xfer_auto = false;
            planner.xfer_tof_log = (float)std::log10(pc.tof_min);
            planner.xfer_t_dep = planner.pc_computed_at + pc.t_dep_min;
            // By identity: the index is only this frame's address for the
            // target, and the plan outlives reshuffles of the list.
            planner.xfer_plan_target = planner.xfer_sel;
            planner.xfer_from_porkchop = true;
            // A plan IS a live solution: the countdown and the burn direction
            // need one, so arming it turns planning back on.
            planner.xfer_compute = true;
            setWinOpen(W_Target, true);
        }
        if(pc_busy) { ImGui::EndDisabled(); }

        // Heatmap: total dv over (departure delay x, ToF y), stored ToF-major (rows =
        // ToF). A texture, not ImPlot::PlotHeatmap: that LUTs the raw cell value, so
        // NaN cells read out of bounds and assert. dv_hi is the 95th percentile --
        // the absolute max is a narrow unphysical spike at the shortest ToFs.
        double lo = pc.dv_min;
        double hi = (pc.dv_hi > lo) ? pc.dv_hi : lo;
        const int w = pc.n_dep, h = pc.n_tof;
        // A CACHE of pc: px and the texture only change when a sweep lands, so gate both
        // on pc_rev. px keeps its peak capacity, so the largest grid ever swept stays
        // resident.
        static Texture *pc_tex = nullptr;
        static std::vector<unsigned char> px;   // persists across frames
        static int tex_w = 0, tex_h = 0, tex_rev = -1;
        // One read of the stamp: tex_rev must name the pixels built below.
        const int rev = planner.pc_rev;
        if(rev != tex_rev) {
            px.resize((size_t)w * h * 4);
            for(int j = 0; j < h; j++) {
                for(int i = 0; i < w; i++) {
                    const double dv = pc.total_dv[(size_t)j * w + i];
                    unsigned char *p = &px[((size_t)j * w + i) * 4];
                    if(std::isnan(dv)) {
                        p[0] = p[1] = p[2] = 80;   // gray = no solution
                    } else {
                        const float t = (float)((dv - lo) / (hi - lo));
                        const unsigned int c = ramp_color(t);
                        p[0] = (unsigned char)(c & 0xff);
                        p[1] = (unsigned char)((c >> 8) & 0xff);
                        p[2] = (unsigned char)((c >> 16) & 0xff);
                    }
                    p[3] = 255;
                }
            }
            if(!pc_tex || tex_w != w || tex_h != h) {
                if(pc_tex) { delete pc_tex; }
                pc_tex = make_texture_r8(w, h, px.data());
                tex_w = w;
                tex_h = h;
            } else {
                upload_texture_r8(pc_tex, w, h, px.data());
            }
            tex_rev = rev;
        }
        // The fill indexes total_dv as w x h and the Image derefs the texture: both must
        // match the grid on screen.
        assert(pc.total_dv.size() == (size_t)w * h && pc_tex
               && tex_w == w && tex_h == h);
        // The color bar: a 1 x 64 viridis strip, lo at the bottom.
        static Texture *bar_tex = nullptr;
        if(!bar_tex) {
            unsigned char bar[64 * 4];
            for(int i = 0; i < 64; i++) {
                const unsigned int c = ramp_color((float)i / 63.0f);
                bar[i * 4 + 0] = (unsigned char)(c & 0xff);
                bar[i * 4 + 1] = (unsigned char)((c >> 8) & 0xff);
                bar[i * 4 + 2] = (unsigned char)((c >> 16) & 0xff);
                bar[i * 4 + 3] = 255;
            }
            bar_tex = make_texture_r8(1, 64, bar);
        }
        // Fixed display size (the window auto-fits around it).
        const float img_sz = 420.0f;
        const ImVec2 img_tl = ImGui::GetCursorScreenPos();
        ImGui::Image((ImTextureID)(std::intptr_t)pc_tex->id,
                     ImVec2(img_sz, img_sz), ImVec2(0, 1), ImVec2(1, 0));
        /* Overlays. Data -> pixel: x is delay from the grid's POST instant
           (pc_computed_at), y is ToF, and the flipped uv pair puts tof_lo at the
           BOTTOM. Both spans are guarded: the sliders can be dragged flat
           (lo == hi), which would divide by zero. */
        const double dep_span = pc.t_dep_hi - pc.t_dep_lo;
        const double tof_span = pc.tof_hi - pc.tof_lo;
        if(dep_span > 0.0 && tof_span > 0.0) {
            auto plot_px = [&](double dep, double tof) {
                return ImVec2(img_tl.x + (float)((dep - pc.t_dep_lo) / dep_span) * img_sz,
                              img_tl.y + img_sz
                                     - (float)((tof - pc.tof_lo) / tof_span) * img_sz);
            };
            ImDrawList *dl = ImGui::GetWindowDrawList();
            /* The range sliders set the NEXT sweep's window: draw the crop box
               before it is paid for, and only inside the swept range. Lines run
               2 px past the plot: at the border they would be hard to tell from
               it once the heatmap's colours reach the edge. */
            const ImU32 pending_col = IM_COL32(255, 255, 255, 230);
            const float over = 2.0f;
            auto vline = [&](double dep) {
                if(dep < pc.t_dep_lo || dep > pc.t_dep_hi) { return; }
                const float x = plot_px(dep, pc.tof_lo).x;
                dl->AddLine(ImVec2(x, img_tl.y - over),
                            ImVec2(x, img_tl.y + img_sz + over), pending_col, 1.0f);
            };
            auto hline = [&](double tof) {
                if(tof < pc.tof_lo || tof > pc.tof_hi) { return; }
                const float y = plot_px(pc.t_dep_lo, tof).y;
                dl->AddLine(ImVec2(img_tl.x - over, y),
                            ImVec2(img_tl.x + img_sz + over, y), pending_col, 1.0f);
            };
            if(planner.pcCustomDep) {
                vline(planner.pcDepLo);
                vline(planner.pcDepHi);
            }
            if(planner.pcCustomTof) {
                hline(planner.pcTofLo);
                hline(planner.pcTofHi);
            }
            /* The armed plan: the axis is delay from the sweep, so subtract the
               grid's posted stamp. ToF is the "Send best" pin, or auto's current
               recommendation. Off the swept range nothing draws -- the plot shows
               what was swept; the Target window still carries the plan. */
            if(planner.xfer_from_porkchop && planner.xfer_t_dep > 0.0) {
                const double dep = planner.xfer_t_dep - planner.pc_computed_at;
                const double tof = xfer.valid ? xfer.sol.tof
                                             : std::pow(10.0, xfer_tof_log);
                if(dep >= pc.t_dep_lo && dep <= pc.t_dep_hi
                   && tof >= pc.tof_lo && tof <= pc.tof_hi) {
                    const ImVec2 c = plot_px(dep, tof);
                    const ImU32 plan_col = IM_COL32(255, 255, 255, 255);
                    dl->AddLine(ImVec2(c.x - 9.0f, c.y), ImVec2(c.x + 9.0f, c.y), plan_col, 1.5f);
                    dl->AddLine(ImVec2(c.x, c.y - 9.0f), ImVec2(c.x, c.y + 9.0f), plan_col, 1.5f);
                    dl->AddCircle(c, 5.0f, plan_col, 0, 1.5f);
                }
            }
        }
        ImGui::SameLine();
        // Colorbar: hi at the top, lo at the bottom, labels aligned to the bar.
        ImGui::BeginGroup();
            ImGui::Text("%.0f", hi);
            ImGui::Image((ImTextureID)(std::intptr_t)bar_tex->id,
                         ImVec2(16.0f,
                                std::max(20.0f, img_sz -
                                         ImGui::GetTextLineHeight() * 2.0f)),
                         ImVec2(0, 1), ImVec2(1, 0));
            ImGui::Text("%.0f", lo);
        ImGui::EndGroup();
        char pc_min[40];
        ImGui::TextDisabled("x: departure delay  %.0f .. %.0f s (min %s)",
                            pc.t_dep_lo, pc.t_dep_hi,
                            fmt_time(pc.t_dep_min, pc_min, sizeof pc_min));
        ImGui::TextDisabled("y: time of flight   %.0f .. %.0f s (min %s)",
                            pc.tof_lo, pc.tof_hi, fmt_time(pc.tof_min, pc_min, sizeof pc_min));
        ImGui::TextDisabled("bar: dv in m/s (top = max)   gray: no solution");
    });

    /* Surface Map: the chosen body's surface as an equirectangular 2-D map with the
       ship's position + orbit overlaid. The pixel buffer is computed on demand on the
       background worker and cached. */
    drawWin(g, W_SurfaceMap, [&] {
        // Body to map: item 0 = "active ship's body" (surfmap.body == nullptr, the
        // map follows the ship). The list is rebuilt every frame, so the vector and
        // the item-0 label are static: sm_items never outlives the bytes it points
        // at. (Whether a 659-row combo is a usable widget: #797.)
        static std::vector<const char *> sm_items;
        static char sm_active[160];
        if(ship && ship->m_parent) {
            snprintf(sm_active, sizeof(sm_active), "active ship's body (%s)",
                     ship->m_parent->name.c_str());
        } else {
            snprintf(sm_active, sizeof(sm_active), "active ship's body");
        }
        int sm_sel = 0;
        sm_items.clear();
        sm_items.reserve(sys.bodies.size() + 1);
        sm_items.push_back(sm_active);
        for(auto *b : sys.bodies) {
            sm_items.push_back(b->name.c_str());
            if(g.surfmap.body == b) { sm_sel = (int)sm_items.size() - 1; }
        }
        uiCombo("Body", &sm_sel, sm_items.data(), (int)sm_items.size());
        g.surfmap.body = (sm_sel > 0 && sm_sel <= (int)sys.bodies.size())
            ? sys.bodies[sm_sel - 1]
            : nullptr;

        TerrainBody *sm_body = g.surfmap.body
            ? g.surfmap.body
            : (ship && ship->m_parent ? ship->m_parent : sys.home);
        if(sm_body == nullptr) {
            ImGui::Text("No body to map (no ship, no system bodies).");
            return;
        }

        // Pan/zoom view of the map (the orbital map's idiom): sm_scale = 1 fits the
        // viewport, >1 zooms in; sm_pan offsets the image's top-left from the
        // viewport's. Persists across body switches; Reset view clears it.
        static ImVec2 sm_pan = ImVec2(0.0f, 0.0f);
        static float sm_scale = 1.0f;

        // Auto-compute when there is no map yet, it was computed for a different body, or
        // it is the wrong PICTURE: px holds one base at a time, so a map-type change re-bakes
        // rather than relabelling the previous type's pixels (#745).
        // Not mid-sweep: the last one lands for the body it was posted for.
        if(g.surfmap.in_flight == 0 &&
           (!g.surfmap.valid || g.surfmap.body_name != sm_body->name
            || g.surfmap.baked_type != g.surfmap.map_type
            || g.surfmap.baked_level != g.surfmap.level)) {
            surfmapCompute(g);
        }

        // Read AFTER the auto-compute above so a just-posted job shows the state.
        const bool sm_busy = g.surfmap.in_flight > 0;

        if(sm_busy) { ImGui::BeginDisabled(); }
        if(ImGui::Button("Refresh  (M)")) {
            surfmapCompute(g);
        }
        if(sm_busy) { ImGui::EndDisabled(); }
        ImGui::SameLine();
        if(ImGui::Button("Reset view")) {
            sm_pan = ImVec2(0.0f, 0.0f);
            sm_scale = 1.0f;
        }
        ImGui::SameLine();
        /* Which picture (#745): both choosers read the table in surfmap.h, so a new
           map type is one row there and no new widget here. Changing the type
           re-bakes -- the base is one buffer -- so it is disabled mid-sweep like
           Refresh, and the level follows the type's first level. */
        static const char *sm_types[kMapTypeCount];
        for(int i = 0; i < kMapTypeCount; i++) { sm_types[i] = kSurfMapTypes[i].name; }
        if(sm_busy) { ImGui::BeginDisabled(); }
        /* Narrow on purpose: the window's default item width is the whole content
           region, at which the map type cannot share a line with Refresh/Reset.
           The level stays a COMBO even with one option -- a label would be a
           second kind of widget in a space built for one. */
        ImGui::PushItemWidth(126.0f);
        int sm_type = g.surfmap.map_type;
        if(uiCombo("Map", &sm_type, sm_types, kMapTypeCount)) {
            g.surfmap.map_type = sm_type;
            g.surfmap.level = (int)kSurfMapTypes[sm_type].levels[0];
        }
        ImGui::SameLine();
        /* Table-driven, ONE code path: the combo's index is a position in THIS
           type's level list, not the global enum, so a state left holding a level
           the type does not list is healed instead of indexing out of range. */
        const SurfMapTypeSpec &sm_spec = kSurfMapTypes[g.surfmap.map_type];
        const char *sm_here[kLevelCount];
        for(int i = 0; i < sm_spec.n_levels; i++) {
            sm_here[i] = kSurfLevelNames[sm_spec.levels[i]];
        }
        int sm_level = 0;
        for(int i = 0; i < sm_spec.n_levels; i++) {
            if(sm_spec.levels[i] == (SurfLevel)g.surfmap.level) { sm_level = i; }
        }
        ImGui::PushItemWidth(90.0f);
        if(uiCombo("Level", &sm_level, sm_here, sm_spec.n_levels)) {
            g.surfmap.level = (int)sm_spec.levels[sm_level];
        }
        ImGui::PopItemWidth();
        ImGui::PopItemWidth();
        if(sm_busy) { ImGui::EndDisabled(); }
        // Overlay-only: the terminator is pre-baked as a separate texture, so toggling
        // is a free show/hide -- no re-bake, no disable mid-sweep. It reads over any
        // base, including a temperature map (#745).
        bool shade = g.surfmap.shade;
        if(ImGui::Checkbox("Sun shading", &shade)) { g.surfmap.shade = shade; }
        ImGui::SameLine();
        // Overlay-only: no re-bake, so no need to disable it mid-sweep.
        bool sml = g.surfmap.site_labels;
        if(ImGui::Checkbox("Site labels", &sml)) { g.surfmap.site_labels = sml; }
        /* The map is a SNAPSHOT (#746): nothing redraws it while the sim runs, and a
           frozen temperature field reads like stopped weather. Print the bake instant,
           also while a fresh bake is in flight. Same number --surfmap-log prints as t=. */
        if(g.surfmap.valid) {
            ImGui::SameLine();
            uiTextDisabled("   baked t=%.1fs", g.surfmap.baked_t);
        }
        if(sm_busy) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f),
                               "   mapping ...");
        }

        if(!g.surfmap.valid || g.surfmap.px.empty()) {
            if(sm_busy) {
                ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f),
                                   "Mapping the surface ...");
                ImGui::TextDisabled("The map appears here when it lands.");
            } else {
                ImGui::Text("No map yet: press Refresh (or M).");
            }
            return;
        }

        // LINEAR filtering: a smooth map, unlike the Porkchop's discrete cells.
        // Base albedo + terminator overlay are published together (one rev).
        static Texture *sm_tex = nullptr;
        static int sm_tex_w = 0, sm_tex_h = 0, sm_tex_rev = -1;
        if(g.surfmap.rev != sm_tex_rev) {
            if(!sm_tex || sm_tex_w != g.surfmap.w || sm_tex_h != g.surfmap.h) {
                if(sm_tex) { delete sm_tex; }
                sm_tex = make_texture_r8(g.surfmap.w, g.surfmap.h,
                                        g.surfmap.px.data(), /*linear=*/true);
                sm_tex_w = g.surfmap.w;
                sm_tex_h = g.surfmap.h;
            } else {
                upload_texture_r8(sm_tex, g.surfmap.w, g.surfmap.h,
                                  g.surfmap.px.data());
            }
            sm_tex_rev = g.surfmap.rev;
        }
        static Texture *sm_shade_tex = nullptr;
        static int sm_shade_tex_w = 0, sm_shade_tex_h = 0, sm_shade_tex_rev = -1;
        if(g.surfmap.rev != sm_shade_tex_rev) {
            if(!sm_shade_tex || sm_shade_tex_w != g.surfmap.w
               || sm_shade_tex_h != g.surfmap.h) {
                if(sm_shade_tex) { delete sm_shade_tex; }
                sm_shade_tex = make_texture_r8(g.surfmap.w, g.surfmap.h,
                                              g.surfmap.shade_px.data(),
                                              /*linear=*/true);
                sm_shade_tex_w = g.surfmap.w;
                sm_shade_tex_h = g.surfmap.h;
            } else {
                upload_texture_r8(sm_shade_tex, g.surfmap.w, g.surfmap.h,
                                  g.surfmap.shade_px.data());
            }
            sm_shade_tex_rev = g.surfmap.rev;
        }

        // The map fills the window's content width (2:1 equirectangular). Buffer row 0 is
        // the north pole and GL row 0 the drawn rect's top, so the default uv draws it
        // unflipped (the Porkchop heatmap flips).
        // ImMax: this imgui's GetContentRegionAvail is not clamped to 0.
        const float sm_img_w = ImMax(0.0f, ImGui::GetContentRegionAvail().x);
        const float sm_img_h = sm_img_w * 0.5f;
        const ImVec2 sm_p0 = ImGui::GetCursorScreenPos();
        // The viewport is the scale-1 image rect; the zoomed image is clipped to it.
        const ImVec2 sm_vp_max = ImVec2(sm_p0.x + sm_img_w, sm_p0.y + sm_img_h);
        const ImVec2 sm_img_min = ImVec2(sm_p0.x + sm_pan.x, sm_p0.y + sm_pan.y);
        const ImVec2 sm_img_max = ImVec2(sm_img_min.x + sm_img_w * sm_scale,
                                        sm_img_min.y + sm_img_h * sm_scale);
        const float sm_img_w_s = sm_img_w * sm_scale;   // zoomed width: one seam wrap

        ImDrawList *dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(sm_p0, sm_vp_max, true);
        dl->AddImage((ImTextureID)(std::intptr_t)sm_tex->id,
                     sm_img_min, sm_img_max);
        // Terminator overlay: black with alpha = (1 - shade); the default
        // src-alpha-over blend multiplies the albedo by shade. Same zoom transform.
        if(g.surfmap.shade && sm_shade_tex) {
            dl->AddImage((ImTextureID)(std::intptr_t)sm_shade_tex->id,
                         sm_img_min, sm_img_max);
        }
        dl->PopClipRect();

        // An invisible button sized to the VIEWPORT (not the zoomed image) captures the
        // mouse, so a left-drag pans the map instead of moving the window.
        ImGui::InvisibleButton("##smnav", ImVec2(sm_img_w, sm_img_h));
        // Hover state of the button (must be read while it is the last item).
        const bool sm_hover = ImGui::IsItemHovered();
        const ImGuiIO &sm_io = ImGui::GetIO();
        if(sm_hover && sm_io.MouseWheel != 0.0f) {
            // Wheel zooms to the cursor (the map point under the mouse stays put).
            const float factor = (sm_io.MouseWheel > 0.0f) ? 0.8f : 1.25f;
            float new_scale = sm_scale * factor;
            if(new_scale < 1.0f) { new_scale = 1.0f; }
            if(new_scale > 8.0f) { new_scale = 8.0f; }
            const ImVec2 mouse = ImGui::GetMousePos();
            const float u = (mouse.x - sm_img_min.x) / sm_scale;
            const float v = (mouse.y - sm_img_min.y) / sm_scale;
            sm_pan.x = (mouse.x - u * new_scale) - sm_p0.x;
            sm_pan.y = (mouse.y - v * new_scale) - sm_p0.y;
            sm_scale = new_scale;
        }
        if(ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            sm_pan.x += sm_io.MouseDelta.x;
            sm_pan.y += sm_io.MouseDelta.y;
        }

        // map_px is the overlay law (equirect.h:equirectOverlayPixel), NOT equirectPixel's
        // (h-1) texture rows: continuous coords keep every overlay consistent with each
        // other; the gap to the colour sample is bounded and tested (#845). Zoom/pan fold
        // in here so every overlay tracks the view.
        const ImVec4 sm_bg = ImGui::GetStyle().Colors[ImGuiCol_WindowBg];
        const ImU32 sm_ink = contrastingColor(sm_bg);
        const ImU32 sm_ship =
            ImGui::GetColorU32(ImVec4(0.20f, 0.80f, 0.40f, 1.0f));
        auto map_px = [&](double lon, double lat) {
            double ou = 0.0, ov = 0.0;
            equirectOverlayPixel(lon, lat, ou, ov);
            const double u = ou * (double)sm_img_w * sm_scale;
            const double v = ov * (double)sm_img_h * sm_scale;
            return ImVec2(sm_img_min.x + (float)u, sm_img_min.y + (float)v);
        };

        // Graticule + orbit extend beyond the viewport when zoomed: clip them.
        dl->PushClipRect(sm_p0, sm_vp_max, true);

        // Graticule: faint, under the orbit line.
        const ImU32 grat_faint =
            ImGui::GetColorU32(ImVec4(1.0f, 1.0f, 1.0f, 0.12f));
        const ImU32 grat_eq =
            ImGui::GetColorU32(ImVec4(1.0f, 1.0f, 1.0f, 0.25f));
        for(int deg = -60; deg <= 60; deg += 30) {
            const ImVec2 a = map_px(0.0, (double)deg * std::numbers::pi / 180.0);
            const ImVec2 b = map_px(2.0 * std::numbers::pi, (double)deg * std::numbers::pi / 180.0);
            dl->AddLine(a, b, deg == 0 ? grat_eq : grat_faint, 1.0f);
        }
        for(int deg = 0; deg < 360; deg += 45) {
            const double lon = (double)deg * std::numbers::pi / 180.0;
            const ImVec2 a = map_px(lon, std::numbers::pi * 0.5);
            const ImVec2 b = map_px(lon, -std::numbers::pi * 0.5);
            dl->AddLine(a, b, grat_faint, 1.0f);
        }

        // The ship's orbit, only when the ship orbits this body (a conic about another
        // body is meaningless here).
        if(ship && sm_body == ship->m_parent && g.hud.view.mu > 0.0) {
            const double &mu = g.hud.view.mu;
            const glm::dvec3 &orbit_pos = g.hud.view.orbit_pos;
            const glm::dvec3 &orbit_vel = g.hud.view.orbit_vel;
            // N matches the Orbital Map: the cache is keyed on N and both maps draw the same
            // ship in one frame.
            const int N = 64;
            const bool closed = (o.traj == TrajectoryClass::Elliptic);
            const std::vector<glm::dvec3> *pts = nullptr;
            if(closed) {
                // Per-ship cache (shared with the Orbital Map), trusted only while on rails.
                pts = &orbit_caches[(const void *)ship].sample(
                    orbit_pos, orbit_vel, mu, N, ship->onRails);
            } else {
                // Open arc: the map spans the whole body, so cap it a couple of ship radii out.
                const double r_cap =
                    std::max(4.0 * o.periapsis_r, o.distance) * 2.0;
                // Same per-ship entry: no key to hit, but the buffer reuse
                // keeps the per-frame redraw off the malloc path.
                pts = &orbit_caches[(const void *)ship].sampleOpen(
                    orbit_pos, orbit_vel, mu, N, r_cap);
            }
            if(pts && !pts->empty()) {
                // The points live in the ship's non-rotating frame, the map's pixels in the body's
                // ROTATING frame: transforming each point gives the orbit's GROUND TRACK.
                Frame *inertial = ship->frame->getNonRotFrame();
                Frame *rot = sm_body->frame->getRotFrame();
                const glm::dmat3 O = inertial->GetOrientRelTo(rot);
                const glm::dvec3 P = inertial->GetPositionRelTo(rot);
                // Point (inertial frame) -> (lon, lat, pixel); false if degenerate.
                auto to_px = [&](const glm::dvec3 &p, ImVec2 &px) -> bool {
                    const glm::dvec3 pr = O * p + P;
                    const double l = glm::length(pr);
                    if(l < 1e-9) { return false; }
                    double lon, lat;
                    equirectLonLat(pr / l, lon, lat);
                    px = map_px(lon, lat);
                    return true;
                };
                // Broken at the antimeridian: the map's edges are the SAME meridian; surfmapWraps
                // detects the >half-turn jump.
                double prev_lon = -1.0e300;
                // Reused buffer (as drawDebrisBelts' pi/po): this redraws
                // every frame, and a 64-point orbit grows a fresh vector each time.
                static std::vector<ImVec2> seg;
                seg.clear();
                seg.reserve(pts->size());
                for(size_t i = 0; i < pts->size(); i++) {
                    const glm::dvec3 pr = O * (*pts)[i] + P;
                    const double l = glm::length(pr);
                    if(l < 1e-9) { continue; }
                    double lon, lat;
                    equirectLonLat(pr / l, lon, lat);
                    if(prev_lon > -1.0e299 && surfmapWraps(prev_lon, lon)) {
                        if(seg.size() >= 2) {
                            dl->AddPolyline(seg.data(), (int)seg.size(),
                                            sm_ship, 1.0f);
                        }
                        seg.clear();
                    }
                    seg.push_back(map_px(lon, lat));
                    prev_lon = lon;
                }
                if(seg.size() >= 2) {
                    dl->AddPolyline(seg.data(), (int)seg.size(),
                                    sm_ship, 1.0f);
                }
                // Apsides (closed, non-circular): propagate to each exactly, as in the Orbital Map.
                if(closed && o.ecc > 1e-3) {
                    glm::dvec3 ap_p, tmp;
                    ImVec2 apx;
                    if(o.time_to_peri > 0.0) {
                        propagateKepler(orbit_pos, orbit_vel, mu,
                                       o.time_to_peri, ap_p, tmp);
                        if(to_px(ap_p, apx)) {
                            dl->AddCircleFilled(apx, 4.0f, sm_ship);
                        }
                    }
                    if(o.time_to_apo > 0.0) {
                        propagateKepler(orbit_pos, orbit_vel, mu,
                                       o.time_to_apo, ap_p, tmp);
                        if(to_px(ap_p, apx)) {
                            dl->AddCircleFilled(apx, 4.0f, sm_ship);
                        }
                    }
                }
            }
        }

        dl->PopClipRect();

        /* StaticBuilding::dir is a unit up in the body's ROTATING frame -- the very frame
           the map's pixels are baked in (equirect.h) -- so a site's pixel is equirectLonLat
           straight, no transform. */
        /* The glyph's radius, needed before the marks exist: the seam test below asks
           whether a glyph touches an edge, so the size is a property of the mark list,
           not of the paint loop. */
        const float sr = 5.0f;
        struct SiteMark { ImVec2 px; const std::string *name; const std::string *id;
                          double lon, lat; bool runway; bool twin; };
        // Reused, rebuilt every frame the window is open; the name pointers are into
        // the body's pads, which outlive the frame. One entry per thing the window
        // DRAWS (#1133): a site straddling the seam occupies two -- see the wrap below.
        static std::vector<SiteMark> site_marks;
        site_marks.clear();
        site_marks.reserve(sm_body->pads.size() * 2);
        for(const StaticBuilding *p : sm_body->pads) {
            if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
            // Driven sites have no FIXED surface lat/lon: an orbital pin would land
            // on the default dir (the pole). Both live on the orbital and Tracking
            // maps now (drawMapStations, #872).
            if(p->driven()) { continue; }
            double lon, lat;
            equirectLonLat(p->dir, lon, lat);
            const ImVec2 px = map_px(lon, lat);
            site_marks.push_back({ px, &p->display_name, &p->id, lon, lat,
                                   p->isRunway(), false });
            /* The map's left and right edges are the SAME meridian, so a glyph that
               touches one gets a wrapped COPY as a full mark: painted inline it would
               be invisible to the name board, the hover scan and [surfmark] (#1324). */
            if(px.x - sm_img_min.x < sr || sm_img_max.x - px.x < sr) {
                const bool off_left = px.x - sm_img_min.x < sr;
                const ImVec2 q(off_left ? px.x + sm_img_w_s
                                        : px.x - sm_img_w_s, px.y);
                /* ... but only when the copy is on screen: the map does not tile when
                   zoomed, so past scale 1 the wrapped pixel is off screen and would
                   claim name ground nobody looks at. */
                if(q.x > sm_p0.x - sr && q.x < sm_vp_max.x + sr) {
                    site_marks.push_back({ q, &p->display_name, &p->id, lon, lat,
                                           p->isRunway(), true });
                }
            }
        }
        /* The MARKS, published by the code that DRAWS them: the bake's sites= can stay
           green while this loop draws nothing (#1133). One marks=0 row when the body
           has none, so a vanishing set cannot hide behind earlier frames. Degrees, not
           pixels: a case that reddens on resize pins nothing (#872). */
        const bool sm_pub_due = g.args.surfmap_log
                             && g.logDue(kGateSurfMark, g.logClockMs(), 1000);
        if(sm_pub_due && site_marks.empty()) {
            printf("[surfmark] t=%.1fs body=\"%s\" marks=0\n",
                   g.time, sm_body->name.c_str());
            fflush(stdout);
        }
        if(!site_marks.empty()) {
            const ImU32 site_fill =
                ImGui::GetColorU32(ImVec4(0.95f, 0.72f, 0.20f, 1.0f));
            /* A STRIP gets its own mark (#1284): apex down and cool where a pad points
               up in amber -- same offsets mirrored, one shape family, two channels
               differing so a strip reads as a strip without the label. */
            const ImU32 strip_fill =
                ImGui::GetColorU32(ImVec4(0.45f, 0.80f, 0.95f, 1.0f));
            const ImU32 site_edge =
                ImGui::GetColorU32(ImVec4(0.0f, 0.0f, 0.0f, 0.65f));
            const ImU32 site_text =
                ImGui::GetColorU32(ImVec4(1.0f, 0.92f, 0.65f, 1.0f));
            const ImU32 strip_text =
                ImGui::GetColorU32(ImVec4(0.78f, 0.93f, 1.0f, 1.0f));
            auto tri = [&](const ImVec2 &p, bool apex_down, ImU32 fill) {
                const float ay = apex_down ? sr : -sr;
                const float by = apex_down ? -sr * 0.8f : sr * 0.8f;
                const ImVec2 a(p.x, p.y + ay), b(p.x - sr, p.y + by),
                                c(p.x + sr, p.y + by);
                dl->AddTriangleFilled(a, b, c, fill);
                dl->AddTriangle(a, b, c, site_edge, 1.0f);
            };
            /* #1319: name placement is decided BEFORE painting, in BACKWARDS loop order
               (glyphs paint last-wins, so forward claiming gives a later triangle an
               earlier name). A name without clean ground is DROPPED -- the triangle
               always paints. The log prints label=drawn/hidden/off and side=right/left;
               kind= is what a case can read (#1284). Buffers reused every frame. */
            static std::vector<SurfLabelRect> sm_want;
            static std::vector<char> sm_named;   // 0 dropped, 1 on the right, 2 on the left
            static SurfLabelBoard sm_board;
            sm_want.resize(site_marks.size());
            sm_named.assign(site_marks.size(), 0);
            sm_board.claimed.clear();
            sm_board.claimed.reserve(site_marks.size());
            // With Site labels unticked nothing claims and nothing draws, so sm_named stays all
            // zero and the rows print label="off" side="-" rather than describing a name that the
            // player asked not to see.
            if(g.surfmap.site_labels) {
              /* Two passes, both backwards: every site at home first, then the seam
                 copies (#1324). The home pixel is the mark the player panned to and
                 shows at least as much glyph, so it gets first say on name ground. */
              for(int pass = 0; pass < 2; ++pass) {
                for(size_t i = site_marks.size(); i-- > 0;) {
                    const SiteMark &m = site_marks[i];
                    if((m.twin ? 1 : 0) != pass) { continue; }
                    const ImVec2 ts = ImGui::CalcTextSize(m.name->c_str());
                    const float ty = m.px.y - ts.y * 0.5f;
                    const SurfLabelRect right{ m.px.x + sr + 3.0f, ty,
                                               m.px.x + sr + 3.0f + ts.x, ty + ts.y };
                    const SurfLabelRect left{ m.px.x - sr - 3.0f - ts.x, ty,
                                              m.px.x - sr - 3.0f, ty + ts.y };
                    // Four tiers (fit right, fit left, overlap right, overlap left) and
                    // the VIEWPORT as the bound, both decided in SurfLabelBoard::place --
                    // #1324 and the unit pins in tests/test_surfmap.cpp.
                    const bool took = sm_board.place(right, left, sm_p0.x, sm_vp_max.x,
                                                     sm_want[i]);
                    if(took) {
                        // Which face the name REALLY landed on, not which one was preferred: a
                        // site by the map's edge prefers its left, and the column that says
                        // "right" for a name painted to its glyph's left is a lie. The two x0
                        // differ by more than 2*(sr + 3), so the compare is exact, not tolerant.
                        sm_named[i] = (sm_want[i].x0 == right.x0) ? 1 : 2;
                    }
                    // No else: a dropped name draws nothing, so sm_want[i] is not read
                    // again this frame. label="hidden" is the row's whole report.
                }
              }
            }
            dl->PushClipRect(sm_p0, sm_vp_max, true);
            for(size_t i = 0; i < site_marks.size(); ++i) {
                const SiteMark &m = site_marks[i];
                const ImU32 fill = m.runway ? strip_fill : site_fill;
                // No seam special case: the wrapped copy is its own SiteMark (#1324),
                // so it behaves exactly like the copy at home.
                tri(m.px, m.runway, fill);
                const char *nm = m.name->c_str();
                const SurfLabelRect &want = sm_want[i];
                const bool draw_label = sm_named[i] != 0;
                const char *label_s = !g.surfmap.site_labels ? "off"
                                    : (draw_label ? "drawn" : "hidden");
                // Which side the name ended up on, "-" when it has none: side= differing
                // is what a case reads to tell two names from one smear.
                const char *side_s = sm_named[i] == 1 ? "right" : (sm_named[i] == 2 ? "left" : "-");
                if(sm_pub_due) {
                    /* marks= counts DRAWN copies, so a seam-straddling site counts twice
                       and twin= says which row is which. */
                    printf("[surfmark] t=%.1fs body=\"%s\" marks=%d id=\"%s\" "
                           "kind=\"%s\" label=\"%s\" side=\"%s\" twin=%d "
                           "lon=%.4f deg lat=%.4f deg\n",
                           g.time, sm_body->name.c_str(), (int)site_marks.size(),
                           m.id->c_str(), m.runway ? "runway" : "pad", label_s, side_s,
                           m.twin ? 1 : 0,
                           m.lon * 180.0 / std::numbers::pi,
                           m.lat * 180.0 / std::numbers::pi);
                }
                if(!draw_label) { continue; }
                // AddText has no outline: a dark copy a pixel down-right keeps the label readable.
                dl->AddText(ImVec2(want.x0 + 1.0f, want.y0 + 1.0f), site_edge, nm);
                dl->AddText(ImVec2(want.x0, want.y0), m.runway ? strip_text : site_text, nm);
            }
            if(sm_pub_due) { fflush(stdout); }
            dl->PopClipRect();
        }

        // The dot is the SUB-SATELLITE point -- the ship's COM in the body's ROTATING frame.
        // NOT ship->frame's origin: two frames of the same body share an origin, so the offset
        // is 0 and the dot would vanish on its own body.
        if(ship && sm_body == ship->m_parent) {
            Frame *rot = sm_body->frame->getRotFrame();
            const glm::dvec3 com = ship->get_center_of_mass();
            const glm::dvec3 sp = ship->frame->GetOrientRelTo(rot) * com
                                + ship->frame->GetPositionRelTo(rot);
            const double sl = glm::length(sp);
            if(sl > 1e-9) {
                double lon, lat;
                equirectLonLat(sp / sl, lon, lat);
                const ImVec2 p = map_px(lon, lat);
                /* #1283: ground-track arrow from the dot. view.surf_vel is the COM's velocity
                   in THIS body's rotating frame, so a parked hull reads ~0 and falls inside
                   surfTrackArrow's deadband. The length scale is fixed px per m/s, NOT
                   sm_scale: zooming in must not make the hull faster. */
                const glm::dvec3 up = sp / sl;
                const glm::dvec3 east = equirectEast(up);
                const glm::dvec3 north = equirectNorth(up, east);
                const double vE = glm::dot(view.surf_vel, east);
                const double vN = glm::dot(view.surf_vel, north);
                const SurfArrow ar = surfTrackArrow(vE, vN, 0.35, 1.0, 6.0, 46.0);
                auto trackAt = [&](const ImVec2 &q) {
                    if(ar.len <= 0.0) { return; }
                    const ImVec2 tip(q.x + (float)ar.dx, q.y + (float)ar.dy);
                    dl->AddLine(q, tip, sm_ship, 2.0f);
                    /* A head at +-25 deg, fixed length: a share of the shaft would be a dot
                       when the shaft is at its 6 px floor. */
                    constexpr double kHeadRad = 25.0 * std::numbers::pi / 180.0;
                    const float hl = (float)std::min(9.0, std::max(4.0, ar.len * 0.3));
                    const double ux = ar.dx / ar.len, uy = ar.dy / ar.len;
                    const double ca = std::cos(kHeadRad), sa = std::sin(kHeadRad);
                    for(const double sgn : {-1.0, 1.0}) {
                        dl->AddLine(tip,
                                    ImVec2(tip.x + (float)(hl * (-ux * ca - sgn * uy * sa)),
                                           tip.y + (float)(hl * (-uy * ca + sgn * ux * sa))),
                                    sm_ship, 2.0f);
                    }
                };
                /* #1321: a NOSE tick for a hull the arrow will not draw -- attitude, not
                   speed, so the deadband does not apply; on a windy body a parked hull's
                   nose still moves. Only where the arrow is absent: two directions from one
                   dot would be two answers to one question. */
                const glm::dvec2 sm_nose
                    = surfBearingImage(view.heading * 180.0 / std::numbers::pi);
                auto noseAt = [&](const ImVec2 &q) {
                    if(ar.len > 0.0) { return; }
                    // Outside the 8 px ring, so it reads as part of the mark rather than a hairline.
                    dl->AddLine(ImVec2(q.x + (float)(sm_nose.x * 8.0), q.y + (float)(sm_nose.y * 8.0)),
                                ImVec2(q.x + (float)(sm_nose.x * 17.0),
                                       q.y + (float)(sm_nose.y * 17.0)),
                                sm_ship, 1.5f);
                };
                // Crossing the antimeridian gets a twin on the other side; clip so neither spills.
                // The seam is at the zoomed image's left/right edges (sm_img_min/max).
                const bool near_left  = (p.x - sm_img_min.x) < 8.0f;
                const bool near_right = (sm_img_max.x - p.x) < 8.0f;
                dl->PushClipRect(sm_p0, sm_vp_max, true);
                dl->AddCircleFilled(p, 5.0f, sm_ink);
                dl->AddCircle(p, 8.0f, sm_ship, 0, 1.5f);
                trackAt(p);
                noseAt(p);
                if(near_left || near_right) {
                    const ImVec2 p2(near_left ? p.x + sm_img_w_s
                                             : p.x - sm_img_w_s,
                                    p.y);
                    dl->AddCircleFilled(p2, 5.0f, sm_ink);
                    dl->AddCircle(p2, 8.0f, sm_ship, 0, 1.5f);
                    trackAt(p2);
                    noseAt(p2);
                }
                /* Published on the same gate as the site marks: the figures the arrow is
                   built from, so a case can hold the wiring still. hdg= is dashed when the
                   arrow is not drawn -- the bearing of physics jitter is not a heading
                   (#1283), and dash-for-absence is this log's shared spelling. */
                if(sm_pub_due) {
                    char hdg_s[16];
                    if(ar.len > 0.0) {
                        double hdg = std::atan2(vE, vN) * 180.0 / std::numbers::pi;
                        if(hdg < 0.0) { hdg += 360.0; }
                        snprintf(hdg_s, sizeof hdg_s, "%.1f", hdg);
                    } else {
                        snprintf(hdg_s, sizeof hdg_s, "-");
                    }
                    /* nose= is the hull's bearing, printed whether or not an arrow was drawn
                       (#1321) -- the same figure the Surface window's Hdg row carries, so a
                       case can hold the map's tick against the number the pilot reads. */
                    printf("[surfv] t=%.1fs body=\"%s\" east=%.2f m/s north=%.2f m/s "
                           "hs=%.2f m/s hdg=%s deg arrow=%.1f px nose=%.2f deg\n",
                           g.time, sm_body->name.c_str(), vE, vN,
                           std::hypot(vE, vN), hdg_s, ar.len,
                           view.heading * 180.0 / std::numbers::pi);
                    fflush(stdout);
                }
                dl->PopClipRect();
            }
        }

        // The lat/lon/elev readout is always on screen: this window auto-resizes, so a
        // line that appears and disappears would jitter its height. Off the map (no
        // hover, or panned past the edge) it reads dashes.
        const ImVec2 sm_mouse = ImGui::GetMousePos();
        const double sm_u = (sm_mouse.x - sm_img_min.x) / (sm_img_w * sm_scale);
        const double sm_v = (sm_mouse.y - sm_img_min.y) / (sm_img_h * sm_scale);
        const bool sm_on_map = sm_hover && sm_u >= 0.0 && sm_u <= 1.0
                            && sm_v >= 0.0 && sm_v <= 1.0;
        if(sm_on_map) {
            /* The hovered point inverts map_px -- the overlay law lives in equirect.h (#845).
               The direction feeds GetTerrainHeight straight (same rotating frame); "elev" is
               above SEA LEVEL. The line answers for the exact point under the mouse, not the
               pixel centre, so its figures are self-consistent. */
            double lon = 0.0, lat = 0.0;
            equirectOverlayLonLat(sm_u, sm_v, lon, lat);
            const glm::vec3 dir = equirectDir(lon, lat);
            char elev_s[32];
            /* Height above the sea-level datum -- the wind profile's key (#688) as well as
               the number the line prints. Hoisted: a second GetTerrainHeight call would be
               a second answer. */
            const double sm_elev = (double)sm_body->GetTerrainHeight(dir)
                                 - sm_body->seaLevelRadius();
            // The nearest site under the cursor, so a marker is still identifiable with the
            // labels box off. One suffix on the same line, never a second line.
            char site_s[192] = "";
            const SiteMark *near = nullptr;
            const float kHoverR2 = 14.0f * 14.0f;   // cursor to mark: "the cursor is on this one"
            const float kHereR2 = 14.0f * 14.0f;    // mark to mark: "these stand in one glyph"
            float best = kHoverR2;
            for(const SiteMark &m : site_marks) {
                const float dx = m.px.x - sm_mouse.x;
                const float dy = m.px.y - sm_mouse.y;
                const float d2 = dx * dx + dy * dy;
                if(d2 < best) { best = d2; near = &m; }
            }
            /* #1319: who else stands under that mark -- a dropped name is only a fair trade
               if the name can still be had. Measured MARK to MARK, not mouse to mark: the
               sentence is "these sites stand in one glyph". The count is all of them; the
               line names the two nearest. */
            const SiteMark *u0 = nullptr, *u1 = nullptr;
            float u0d = kHereR2, u1d = kHereR2;
            int under_n = 0;
            if(near != nullptr) {
                for(const SiteMark &m : site_marks) {
                    /* By id, not by entry: a seam twin is the SAME site painted twice
                       (#1324). */
                    if(m.id == near->id) { continue; }
                    const float dx = m.px.x - near->px.x;
                    const float dy = m.px.y - near->px.y;
                    const float d2 = dx * dx + dy * dy;
                    if(d2 > kHereR2) { continue; }
                    /* And skip a second copy of a site already counted: a wrapped map draws
                       one site twice, which would inflate (+N) and name the same airfield
                       twice (#1324). Exact id match only -- alike-looking sites stand. */
                    if(u0 != nullptr && m.id == u0->id) { continue; }
                    under_n++;
                    if(d2 < u0d) { u1 = u0; u1d = u0d; u0 = &m; u0d = d2; }
                    else if(d2 < u1d) { u1 = &m; u1d = d2; }
                }
            }
            if(near != nullptr) {
                int sn;
                if(under_n == 0) {
                    sn = snprintf(site_s, sizeof site_s, "  site: %s%s",
                                  near->runway ? "[runway] " : "[pad] ", near->name->c_str());
                } else {
                    sn = snprintf(site_s, sizeof site_s,
                                  "  site: %s%s (+%d here: %s%s%s%s%s%s)",
                                  near->runway ? "[runway] " : "[pad] ", near->name->c_str(),
                                  under_n,
                                  u0->runway ? "[runway] " : "[pad] ", u0->name->c_str(),
                                  u1 ? ", " : "", u1 ? (u1->runway ? "[runway] " : "[pad] ") : "",
                                  u1 ? u1->name->c_str() : "",
                                  under_n > 2 ? ", ..." : "");
                }
                // A cut line loses the SECOND name, which is the point of the suffix:
                // the two sites would read as one again (#726).
                assert(sn > 0 && sn < (int)sizeof site_s);
            }
            /* #745: the number UNDER THE CURSOR, not a legend row -- every extra row costs
               the fixed-aspect map. surfmapGroundT uses the star the picture was BAKED
               under, never a fresh sample of a moved sun (#687). Celsius here (it is
               weather); log and atlas rows stay kelvin. */
            char gt_s[48] = "";
            /* A body pick posts a re-bake but keeps drawing the old pixels, while this line's
               lat/lon/elev come from the body NOW on screen: quoting the new body's anchor
               against the old colours prints a number that belongs to neither. While the two
               disagree the line dashes (#687's two instants). */
            const bool sm_bake_here = g.surfmap.body_name == sm_body->name;
            if(g.surfmap.baked_type == kMapTemperature) {
                if(!sm_bake_here) {
                    snprintf(gt_s, sizeof gt_s, "  ground - (rebaking)");
                } else if(g.surfmap.temp_ok && g.surfmap.baked_sun_valid) {
                    /* #793: the cursor asks with the LIVE terrain height under the mouse; the
                       bake stored a FLOAT elevation per pixel, so over a ridge the number can
                       outrun the swatch (one profile, relief_K decides it exists). #794: a LAGGED
                       bake means a lagged cursor -- the only difference between the two calls. */
                    const double relief = sm_body->surface.relief_K(sm_elev);
                    const double gt = lagTauActive(g.surfmap.temp_lag_tau)
                        ? groundTemperatureAt(g.surfmap.temp_anchor_K, g.surfmap.temp_knob,
                                              groundForcingLagged(g.surfmap.temp_lag_tau,
                                                                  glm::dvec3(dir),
                                                                  g.surfmap.baked_sun_dir),
                                              relief)
                        : surfmapGroundT(g.surfmap.temp_anchor_K, g.surfmap.temp_knob,
                                         glm::dvec3(dir), g.surfmap.baked_sun_dir, relief);
                    /* ...and the ONE WORD saying which rung priced the anchor (#858): it names
                       the ANCHOR's source, not this pixel's sample -- the number beside it is
                       this pixel's temperature under the bake's star. */
                    char rung_s[24] = "";
                    if(!g.surfmap.temp_rung.empty()) {
                        snprintf(rung_s, sizeof rung_s, " (%s)", g.surfmap.temp_rung.c_str());
                    }
                    const int gn = snprintf(gt_s, sizeof gt_s, "  ground %+.1f C%s",
                                            celsiusOf(gt), rung_s);
                    // Same reason as the wind row's assert: a truncated line drops the
                    // RUNG WORD (#858). Unreachable at 5 bytes of word today.
                    assert(gn > 0 && gn < (int)sizeof gt_s);
                } else {
                    // Which absence, in words: a bare dash would merge "no ground" and
                    // "no swing stated" back into one (#726).
                    snprintf(gt_s, sizeof gt_s, "  ground - (%s)",
                             g.surfmap.temp_block.empty() ? "unavailable"
                                                          : g.surfmap.temp_block.c_str());
                }
            }
            /* #769: on a wind map, the air OVER THE PIXEL under the cursor, through the profile
               the picture was BAKED with at this point's elevation. Same sample-vs-swatch caveat
               as the ground line above; dashed with the reason, because "no air" and "no wind
               stated" are different news (#726). */
            char wind_s[48] = "";
            if(g.surfmap.baked_type == kMapWind) {
                int wn;
                if(!sm_bake_here) {
                    wn = snprintf(wind_s, sizeof wind_s, "  wind - (rebaking)");
                } else if(g.surfmap.wind_ok) {
                    /* The cursor's own lat/lon: a row can answer for one band and not this
                       pixel (#767). The speed is horizontal -- the picture is a ground field. */
                    const glm::dvec3 wv = windAt(g.surfmap.wind_rows, sm_elev,
                                                 glm::degrees(lat), glm::degrees(lon));
                    wn = snprintf(wind_s, sizeof wind_s, "  wind %.1f m/s %s",
                                  std::hypot(wv.x, wv.y), windToward(wv.x, wv.y));
                } else {
                    wn = snprintf(wind_s, sizeof wind_s, "  wind - (%s)",
                                  g.surfmap.wind_block.empty() ? "unavailable"
                                                               : g.surfmap.wind_block.c_str());
                }
                // Truncated here means a truncated reason on the line, which is the one place
                // #726's kept-apart absences could silently merge again.
                assert(wn > 0 && wn < (int)sizeof wind_s);
            }
            /* Wrap at the window: the payload of a crowded readout is its TAIL -- the
               "(+N here: ...)" names are the only way to find a mark the declutter board
               dropped (#1319). A second line only in the crowded case. */
            ImGui::PushTextWrapPos(0.0f);
            uiTextDisabled("cursor: lat %+.1f  lon %.1f  elev %s%s%s%s",
                           glm::degrees(lat), glm::degrees(lon),
                           fmt_dist(sm_elev, elev_s, sizeof elev_s),
                           gt_s, wind_s, site_s);
            ImGui::PopTextWrapPos();
        } else {
            uiTextDisabled("cursor: lat --  lon --  elev --");
        }
    });

    /* The top strip belongs to a dock -- the HUD in flight, the VAB bar -- so the panel
       summoned with F1 takes the middle there rather than burying rows the dock owns
       (#1435). The hub menu also owns the middle and draws last, so no slot is clean there. */
    ui::Options dbgOpts = kWins[W_Debug].opts;
    if(winInScene(g, W_Hud) || winInScene(g, W_VabTopBar)) dbgOpts.slot = ui::Slot::Center;
    drawWin(g, W_Debug, dbgOpts, [&] {
        /* --- dev-only options ---
           These change what OTHER windows offer, so the window is in every scene
           set: it must be reachable before a game is running. The fixtures box
           makes the e2e save roots loadable by hand instead of with --load. */
        bool fixtures = std::find(g.extra_save_roots.begin(),
                                  g.extra_save_roots.end(),
                                  kFixtureRoot)
                     != g.extra_save_roots.end();
        /* kFixtureRoot is cwd-relative on purpose (save.h): outside a repo
           checkout there is nothing to add, so the box is disabled rather than
           lying. */
        const bool fixturesHere = std::filesystem::exists(kFixtureRoot);
        ImGui::BeginDisabled(!fixturesHere);
        if(ImGui::Checkbox("Load e2e fixture saves", &fixtures)) {
            if(fixtures) { g.extra_save_roots.push_back(kFixtureRoot); }
            else { std::erase(g.extra_save_roots, kFixtureRoot); }
            // The sheet rescans at ~1 Hz, so the rows land within a second.
        }
        ImGui::EndDisabled();
        if(!fixturesHere) {
            ImGui::TextDisabled("(no %s/ here)", kFixtureRoot.c_str());
        }

        /* One switch, two effects: "testship": true defs appear in the VAB's Load
           picker AND join the dev tree -- same kind of content (scenario ships
           that are not player-facing). */
        ImGui::Checkbox("Dev vehicles in the VAB picker", &g.dev_vehicles);
        if(!std::filesystem::exists(kFixtureVehicleRoot)) {
            ImGui::TextDisabled("(no %s/ here)", kFixtureVehicleRoot.c_str());
        }
        ImGui::Separator();

        /* #741: uiText rather than ImGui::Text, which is what puts these rows in
           --ui-list's dump (#601): the sun-to-row wiring had no test coverage. */
        uiText("Time: %f", time);
        if(sys.home && sys.home->cal.valid()) {
            CalTime ct = sys.home->cal.at(time);
            if(ct.civil) {
                uiText("Clock:  %04d-%02d-%02d  %02d:%02d:%02d UTC",
                            ct.year, ct.month, ct.day, ct.hh, ct.mm, ct.ss);
            } else if(ct.has_year) {
                uiText("Clock:  Yr %d  Mo %d  Day %d  %02d:%02d:%02d  (%s time)",
                            ct.year, ct.month, ct.day, ct.hh, ct.mm, ct.ss,
                            sys.home->name.c_str());
            } else {
                uiText("Clock:  Day %d  %02d:%02d:%02d  (%s time)",
                            ct.day, ct.hh, ct.mm, ct.ss,
                            sys.home->name.c_str());
            }
            // Solar time at surface lon 0 (#202): the subsolar point is local noon, and the
            // hours follow from an east-positive longitude (#200). Geometric, not a mean-time
            // table; solarSecOfDay() is the same arithmetic tests/test_solar.cpp pins.
            if(g.sun && g.sun != sys.home && sys.home->frame && g.sun->frame) {
                const StarFromBody sv = starFromBody(
                    sys.home->frame->root_pos, g.sun->frame->root_pos,
                    sys.home->frame->getRotFrame()->root_orient);
                if(sv.valid) {
                    double lon = 0.0, lat = 0.0;
                    subsolarLonLat(sv, lon, lat);  // lat is the declination; lon is the clock
                    const int ssec = solarSecOfDay(lon);
                    uiText("Solar:  %02d:%02d:%02d  (at lon 0)",
                                ssec / 3600, (ssec / 60) % 60, ssec % 60);
                }
            }
        }
        // Local date + time on the body the ship is in, when not the home planet.
        TerrainBody *local_body = (ship && ship->frame)
                                ? ship->frame->body : nullptr;
        if(local_body && local_body != sys.home &&
           local_body->cal.valid()) {
            CalTime lt = local_body->cal.at(time);
            if(lt.civil) {
                ImGui::Text("Local:  %s  %04d-%02d-%02d  %02d:%02d:%02d",
                            local_body->name.c_str(),
                            lt.year, lt.month, lt.day, lt.hh, lt.mm, lt.ss);
            } else if(lt.has_year) {
                ImGui::Text("Local:  %s  Yr %d  Mo %d  Day %d  %02d:%02d:%02d",
                            local_body->name.c_str(),
                            lt.year, lt.month, lt.day,
                            lt.hh, lt.mm, lt.ss);
            } else {
                ImGui::Text("Local:  %s  Day %d  %02d:%02d:%02d",
                            local_body->name.c_str(),
                            lt.day, lt.hh, lt.mm, lt.ss);
            }
        }
        /* Everything below is the flown vessel's state; with no vessel the options
           above ARE the window. ui::Window ends the window itself, so returning
           here is safe. */
        if(ship == nullptr || camera == nullptr) { return; }
        ImGui::Text("Patches: %d", ship->m_parent->CountPatches());
        ImGui::Text("Cam speed: %d", cam_speed);
        ImGui::Text("Time Accel: %d%s", time_accel,
                    time_accel >= kRailsWarp ? " (rails)" : "");
        ImGui::Text("Camera altitude: %0.f",
                    glm::length(camera->GetPos()) - ship->m_parent->GetTerrainHeight(glm::normalize(camera->GetPos())));
        ImGui::Text("Camera ASL: %0.f", glm::length(camera->GetPos())
                    - ship->m_parent->seaLevelRadius());
        ImGui::Text("Camera Pos: %.0f %.0f %0.f", camera->GetPos().x, camera->GetPos().y, camera->GetPos().z);
        ImGui::Text("Cam forward: %.2f %.2f %.2f",
                    camera->forward.x, camera->forward.y, camera->forward.z);
        if(ImGui::Button("Print camera pose (CLI args)")) {
            // Copy-paste the printed line after ./osp to relaunch at this view.
            printf("Camera pose:\n");
            printf("--free-cam-pos %.9g %.9g %.9g "
                   "--free-cam-fwd %.9g %.9g %.9g "
                   "--free-cam-up %.9g %.9g %.9g "
                   "--fov %.0f\n",
                   camera->pos.x, camera->pos.y, camera->pos.z,
                   camera->forward.x, camera->forward.y, camera->forward.z,
                   camera->up.x, camera->up.y, camera->up.z,
                   args.camFovDeg);
        }
        char home_d[32], pos_d[32];
        ImGui::Text("Home distance: %s",
                    fmt_dist(glm::length(ship->GetPositionRelTo(ship->controller,
                                                       ship->home->frame)),
                             home_d, sizeof home_d));
        ImGui::Text("Pos: %s", fmt_dist(distance, pos_d, sizeof pos_d));
        ImGui::Text("xyz(%0.f, %0.f, %0.f)", pos.x, pos.y, pos.z);
        ImGui::Text("Vel: %.3fm/s", speed);
        ImGui::Text("xyz(%0.f, %0.f, %0.f)",
                    marker_vel.x, marker_vel.y, marker_vel.z);
        /* Specific orbital energy, J/kg -- the parent's mu is part of the number, so name
           the body (it jumps at an SOI handoff). Redundant with Orbit Info's SMa
           (energy = -mu/2a), hence debug-only: as raw state it is a live integrator check,
           though drag and the per-part gravity-gradient exchange move it too. */
        ImGui::Text("Orb energy (%s): %.6g J/kg", ship->m_parent->name.c_str(),
                    o.energy);

        /* The power BALANCE moved to the Systems window (#649): the EC verdict is a
           player readout; what stays on this overlay is the anatomy behind it --
           which channel is worth what and what the hull asked of it. */

        /* The steering anatomy: what each channel is WORTH, SPENT and ASKED of it.
           Vehicle::AttitudeDelivery (vehicle.h) is the one place that says what each
           channel measures. uiText rows a test can read (#601); --steering-log prints
           the same set with no window open. */
        ImGui::Separator();
        ImGui::Text("Steering");
        {
            const Vehicle::AttitudeAuthority auth = ship->attitudeAuthority();
            const glm::dmat3 ax = ship->attitudeBasis();
            const Vehicle::AttitudeDelivery del = ship->attitudeDelivery();
            /* Wheel authority as the flight model bills it RIGHT NOW, gated by power
               exactly as the laws gate them (#418: a dead ship reads dead), quoted PER
               SHIP AXIS because a drum levers along its own axis only (#576). The spend
               beside it (#599) turned the hull last substep: a gap is hardware refusing. */
            const std::array<double, 3> wh = torqueRpY(del.wheels, ax);
            const std::array<double, 3> wr = actuatorRpY(auth.wheels, ax);
            uiText("Wheel torque (R/P/Y): %.0f / %.0f / %.0f N m, spent %.0f / %.0f / %.0f",
                   wr[0], wr[1], wr[2], wh[0], wh[1], wh[2]);
            /* #608: tvcTorque rides the thrust the last ApplyThrust armed, so it reads
               0 while coasting. A disk not a ball (#425): pitch and yaw only. */
            if(auth.tvcTorqueAvailable > 0.0) {
                const std::array<double, 3> tv = torqueRpY(del.tvc, ax);
                uiText("Gimbal torque, pitch/yaw (this tick / full throttle): %.0f / %.0f N m, spent %.0f / %.0f",
                       auth.tvcTorque, auth.tvcTorqueAvailable, tv[1], tv[2]);
            }
            /* What the hull's fins are WORTH (#426), per ship axis. The spend beside the
               rating is the air's answer: 0 in vacuum, drooping past stall_angle (#494)
               or under a swept plate (#483). */
            if(!auth.surfaces.empty()) {
                const std::array<double, 3> sh = torqueRpY(del.surfaces, ax);
                const std::array<double, 3> sr = actuatorRpY(auth.surfaces, ax);
                uiText("Surface torque (R/P/Y): %.0f / %.0f / %.0f N m, spent %.0f / %.0f / %.0f",
                       sr[0], sr[1], sr[2], sh[0], sh[1], sh[2]);
            }
            /* The ring (#595). The rating is what the bells have LEFT: a held
               translation key owns them first (rcsPlan runs before the capability
               walk), so the row shrinks while strafing -- the priority, visible. The
               spend is the ATTITUDE share of the firing only. */
            if(!auth.rcs.empty()) {
                const std::array<double, 3> rh = torqueRpY(del.rcs, ax);
                const std::array<double, 3> rr = actuatorRpY(auth.rcs, ax);
                uiText("RCS torque (R/P/Y): %.0f / %.0f / %.0f N m, spent %.0f / %.0f / %.0f",
                       rr[0], rr[1], rr[2], rh[0], rh[1], rh[2]);
            }
            /* THE ASK (#599), shown even at zero: a law handed no authority asks
               nothing, so nothing is spent and the hull drifts. */
            const std::array<double, 3> ak = torqueRpY(del.asked, ax);
            uiText("Steering asked (R/P/Y): %.0f / %.0f / %.0f N m",
                   ak[0], ak[1], ak[2]);
            /* The air-relative pair (#498): a reference-frame diagnostic, not a flight
               readout -- inside an atmosphere on a rotating body the conic prograde is
               mostly the ground's own motion, so both can be right and differ. Dashed
               on kAoAFlowFloor: a parked hull's jitter has no heading (#787). */
            if(view.air_dir_valid) {
                uiText("Prg (air): %.2f", glm::degrees(glm::angle(facing_dir, view.air_dir)));
                uiText("Rtg (air): %.2f", glm::degrees(glm::angle(facing_dir, -view.air_dir)));
            } else {
                uiText("Prg (air): -");
            }
        }

        ImGui::Separator();
        ImGui::Text("Aero");
        /* The airframe's physics readout. Every row is uiText so a case can read it off
           the screen (#601); --drag-log / --steering-log print the same figures with no
           window open. */
        if(ship) {
            /* A sign on this panel means direction, not "smaller than the display"
               (#1393, like #560's dash for a lever with none). half_step is that cell's
               last printed digit, so a rounded zero prints without one. */
            auto zsign = [](double v, double half_step = 0.005) {
                return std::fabs(v) < half_step ? 0.0 : v;
            };
            /* #450: Beta, the yaw-plane half of the AoA pair, and the number #463's
               silhouette cache is keyed on next to AoA. Dashed on lastDragBetaValid:
               a parked hull in wind has plenty of flow and still no sideslip (#787). */
            if(ship->lastDragBetaValid) {
                uiText("Beta: %.2f", zsign(glm::degrees(ship->lastDragBeta)));
            } else {
                uiText("Beta: -");
            }
            /* #485: AoA is ONE attitude number; the law acts on per-surface angles, so
               show the SPREAD and the count -- on a rotating airframe the spread is the
               point. Neutral surfaces count only while something wants them (F4,
               --drag-log, an open part window, #492): the SPREAD can move, not a bug. */
            float amin = 0.0f, amax = 0.0f;
            int nsurf = 0;
            for(const Part *p : ship->parts) {
                /* #732: a spread of ANGLES, so it asks the angle gate, not the row gate:
                   averaging a refused angle in would be the invention drag.h refuses. */
                if(!p->aeroAngleValid || p->def == nullptr) { continue; }
                if(nsurf == 0) { amin = amax = p->aeroAlphaDeg; }
                else {
                    amin = std::min(amin, p->aeroAlphaDeg);
                    amax = std::max(amax, p->aeroAlphaDeg);
                }
                ++nsurf;
            }
            if(nsurf > 0) {
                uiText("Srf: %+.1f..%+.1f x%d", zsign(amin, 0.05), zsign(amax, 0.05),
                       nsurf);
            } else {
                uiText("Srf: -");
            }
            /* #499: CLa is what one radian of AoA buys; SM is where the change sits, metres
               BEHIND the COM, + = restoring. CLa prints always -- SM can look healthy while
               a stall droop collapses stiffness (#487). Outside an atmosphere both dash;
               the VAB's buildStability is defs-only, so an all-hull build dashes on the pad. */
            if(ship->lastDragRho > 0.0) {
                uiText("CLa: %.1f m2/rad", zsign(ship->lastLiftSlope, 0.05));
                if(ship->lastStaticValid) {
                    /* The word matches what the number DISPLAYS: "(restoring)" beside a
                       printed +0.00 tells a trimming pilot nothing. Near zero is
                       neutral -- a symmetric lifting hull with its cp at the pivot. */
                    const double sm = zsign(ship->lastStaticMargin);
                    uiText("SM:  %+.2f m %s", sm,
                           sm > 0.0 ? "(restoring)"
                           : (sm < 0.0 ? "(diverging)" : "(neutral)"));
                } else {
                    uiText("SM:  -  (slopes disagree)");
                }
            } else {
                uiText("CLa: -   SM: -");
            }
            /* #1106 (fields from #947/#1097): SideCdA is the crossflow bill -- the share
               of each part's shadow the axial union REFUSED -- SideCp its weighted arm;
               BodyCdA/BodyCp the hull's own normal force and arm (+ = ahead of the pivot,
               the part's PROJECTED CENTROID since #1106, not its bolt). Zeros stay honest. */
            /* One spelling for "a lever, or a refusal to measure one" so the three Arm
               cells cannot drift apart (an absence is a dash, not a zero, #560).
               Caller-owned buffers: these run every frame the window is open. */
            auto armCell = [](char *dst, size_t n, bool valid, double m) {
                if(valid) { snprintf(dst, n, "%.2f m", m); }
                else { snprintf(dst, n, "-"); }
            };
            uiText("Arm = length the torque was bought with; - = none to measure");
            if(ship->lastDragAlphaValid) {
                /* #1388: the Arm column is the family's LEVER (|torque| over its force,
                   both per unit q); SideCp/BodyCp are the signed STATION, dot(r, nose).
                   Neither bounds the other (#1373, #1387): a symmetric hull prints
                   SideCp +0.00 while its Arm DASHES. uiText so --ui-list reads it (#601). */
                char sideArm[16], bodyArm[16];
                armCell(sideArm, sizeof sideArm, ship->lastSideArmValid, ship->lastSideArm);
                armCell(bodyArm, sizeof bodyArm, ship->lastBodyArmValid, ship->lastBodyArm);
                /* The two areas disagree about sign on purpose: SideCdA is a magnitude whose
                   direction lives in its force vector, BodyCdA folds sin(AoA) in so q x it is
                   the signed force the hull takes (vehicle.cpp:4869, #1097; asked in #1438). */
                uiText("SideCdA: %.2f m2   SideCp: %+.2f m   SideArm: %s",
                       zsign(ship->lastSideCdA), zsign(ship->lastSideCpLever), sideArm);
                uiText("BodyCdA: %+.2f m2   BodyCp: %+.2f m   BodyArm: %s",
                       zsign(ship->lastBodyCdA), zsign(ship->lastBodyCpLever), bodyArm);
            } else {
                uiText("SideCdA: -   BodyCdA: -");
            }
            /* #455: where the airframe's FORM drag pushes, weighted by the CdA each part
               pays. SM does not cover this: fins holding a ship straight in a sideslip
               are form drag at an arm. Sign is the other way round from SM -- measured
               AHEAD of the COM: negative = behind = restoring. */
            if(ship->lastDragAlphaValid) {
                /* A FormCp under the row's own display step prints 0.00, so the word has to
                   match it: 0 is nothing charged, never "neutral" (#1393). FormArm joins
                   for the same reason (#1387, #1388) -- a station can be off by an order. */
                char formArm[16];
                armCell(formArm, sizeof formArm, ship->lastFormArmValid, ship->lastFormArm);
                const double formcp = zsign(ship->lastFormCpLever);
                uiText("FormCp: %+.2f m %s   FormArm: %s", formcp,
                       formcp < 0.0 ? "(restoring)"
                       : (formcp > 0.0 ? "(diverging)" : "(nothing charged)"),
                       formArm);
            } else {
                uiText("FormCp: -");
            }
            /* #694: the air's force SPLIT ABOUT THE FLOW, perpendicular over along it;
               a settled engines-off glide covers v/sink = this. Not a stability margin:
               SM/FormCp say whether the hull holds a direction, this says what direction
               costs. Gate shared with --drag-log's Ld= so they cannot drift. */
            double ld = 0.0;
            if(ship->flowLd(ld)) {
                uiText("Ld:  %.2f", zsign(ld));
            } else {
                uiText("Ld:  -  (no flow to score)");
            }
            /* #699: what the air is holding the hull up with, wings and control surfaces
               together -- so comparing this against what the hull weighs is comparing the
               right sum. The --drag-log's |L| and L_up are these same two numbers. */
            /* No zsign on the first cell: glm::length is a magnitude, so it has no sign to
               earn -- the guard belongs on lastLiftVert, which can point either way (#1438). */
            uiText("L:   %.0f N (%.0f N up)", glm::length(ship->lastLiftForce),
                   zsign(ship->lastLiftVert, 0.5));
            uiText("Acc: %.1fm/s2", zsign(ship->feltAccel(), 0.05));
        }
    });

    // Labels abbreviated to <= 3 chars and right-padded so values line up.
    drawWin(g, W_Orbital, [&] {
        char dist_s[32];   // one buffer, reused line by line
        ImGui::Text("Bod: %s (%c)", ship->m_parent->name.c_str(),
                    ship->frame->building ? 'B'
                        : (ship->frame->isRotFrame() ? 'R' : 'I'));
        ImGui::Text("Vel: %.1fm/s", speed);
        /* Two datums on purpose: R/SMa are RADII from the focus, ApA/PeA HEIGHTS above
           mean sea level -- the two never share a word (#404, #405). PeA negative =
           "this arc comes back down". A ship resting on the ground is NOT covered:
           its elements are near-radial fiction, PeA reads underground (#404). */
        ImGui::Text("  R: %s", fmt_dist(distance, dist_s, sizeof dist_s));
        /* Every line below is always present; "-" = the quantity does not exist for
           this orbit class. */
        const double sea_r = ship->m_parent->seaLevelRadius();
        const bool circular = o.traj == TrajectoryClass::Elliptic
                            && (o.apoapsis_r - o.periapsis_r) < 10e3;
        if(o.traj == TrajectoryClass::Elliptic) { ImGui::Text("ApA: %s", fmt_dist(apoapsisAsl(o, sea_r), dist_s, sizeof dist_s)); }
        else { ImGui::Text("ApA: -"); }
        if(o.traj == TrajectoryClass::Elliptic && !circular) { ImGui::Text("ApT: %.1fs", o.time_to_apo); }
        else { ImGui::Text("ApT: -"); }
        ImGui::Text("PeA: %s", fmt_dist(periapsisAsl(o, sea_r), dist_s, sizeof dist_s));
        if(!circular && o.time_to_peri >= 0.0) { ImGui::Text("PeT: %.1fs", o.time_to_peri); }
        else { ImGui::Text("PeT: -"); }
        if(o.period > 0.0) { ImGui::Text("  T: %.1fs", o.period); }
        else { ImGui::Text("  T: -"); }
        /* Plane angles, measured in the plane the orbit map is showing -- the label names it,
           because the number is meaningless without it (#171). In the Orbital view the plane
           IS the orbit: Inc reads 0 by construction, and LAN/LPe dash (no node, no chosen
           zero longitude). */
        ImGui::Text("Inc: %.2f (%s)", glm::degrees(view.plane.inc),
                    refPlaneName(view.ref_plane.mode));
        ImGui::Text("Ecc: %f", o.ecc);
        ImGui::Text("SMa: %s", fmt_dist(o.semi_major, dist_s, sizeof dist_s));
        // LAN needs both a node line and a chosen zero longitude: the Target-orbit
        // slot has the former and not the latter.
        if(view.plane.node_ok && view.plane.lon_ok) { ImGui::Text("LAN: %.2f", glm::degrees(view.plane.lan)); }
        else { ImGui::Text("LAN: -"); }
        if(view.plane.lpe_ok) { ImGui::Text("LPe: %.2f", glm::degrees(view.plane.lpe)); }
        else { ImGui::Text("LPe: -"); }
    });

    // Initial size comes from o_telemetry.initial_size: content-fit would clip a 2x2 grid.
    drawWin(g, W_Telemetry, [&] {
        /* Four plots and NOTHING else (#1388): a window sized for the grid cannot host text
           appended after cells positioned with SetCursorPos -- it starts below the client
           area and is never painted. The aero readout moved to Game Debug. */
        // Cells positioned explicitly (SetCursorPos) so the grid stays a clean 2x2.
        // GetContentRegionAvail is the whole client area here.
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float cw = (avail.x - gap) * 0.5f;
        const float ch = (avail.y - gap) * 0.5f;
        const ImVec2 origin = ImGui::GetCursorPos();
        for(int r = 0; r < 2; r++) {
            for(int c = 0; c < 2; c++) {
                const int idx = r * 2 + c;
                ImGui::SetCursorPos(ImVec2(origin.x + c * (cw + gap),
                                            origin.y + r * (ch + gap)));
                char id[16];
                snprintf(id, sizeof(id), "##tc%d", idx);
                ImGui::BeginChild(id, ImVec2(cw, ch));
                draw_telemetry_cell(g, idx);
                ImGui::EndChild();
            }
        }
    });

    // Labels right-padded to 3 chars, same as ORBITAL.
    drawWin(g, W_Surface, [&] {
        char dist_s[32];
        const TerrainBody *b = ship->m_parent;
        const double altAsl = view.alt_asl;
        // Bme/Sit: the science identity of this pose (game.h poseSituation). "-" when there
        // is no biome to name.
        const PoseSituation ps = poseSituation(
            b, glm::normalize(glm::vec3(view.surf_pos)), altAsl, ship->isGrounded());
        ImGui::Text("Bme: %s", ps.biome != Biome::None
                                   ? capitalizeFirst(biomeName(ps.biome)).c_str()
                                   : "-");
        ImGui::Text("Sit: %s", capitalizeFirst(situationName(ps.situation)).c_str());
        ImGui::Text("Alt: %s", fmt_dist(view.alt_agl, dist_s, sizeof dist_s));
        ImGui::Text("ASL: %s", fmt_dist(altAsl, dist_s, sizeof dist_s));
        ImGui::Text(" Vs: %.2fm/s", ver_speed);
        ImGui::Text(" Hs: %.2fm/s", hor_speed2);
        /* #717: the frame split. Hs is speed over the GROUND; Tas is speed through the AIR --
           the magnitude the drag law, Mach gate and jet intake answer to (Vehicle::
           airRelativeVel). Tas is 3D, so it is not Hs plus/minus the Wind row. Dashed on
           kAoAFlowFloor rather than printing 0.0001 for a parked hull. */
        if(view.air_dir_valid) {
            ImGui::Text("Tas: %.2fm/s", glm::length(view.air_vel));
        } else {
            ImGui::Text("Tas: -");
        }
        /* The body's own wind at THIS altitude and place, interpolated the way the aero law
           does (#688); lat/lon are part of the question (#767). Ground-relative, NOT the
           Hs-Tas difference. Always drawn (#968), two absences kept apart (#726), and a
           NUMBER only where there is air (#788: the wind table has no ceiling row). */
        if(airDensity(dragAtm(b->surface.atmosphere, *b), altAsl) > 0.0) {
            if(b->surface.atmosphere.has_wind()) {
                const glm::dvec3 wnd = windAt(b->surface.atmosphere.wind, altAsl,
                                              glm::degrees(latitude), glm::degrees(longitude));
                uiText("Wind: %.1fm/s %s", std::hypot(wnd.x, wnd.y),
                       windToward(wnd.x, wnd.y));
            } else {
                uiText("Wind: - (no wind)");
            }
        } else {
            uiText("Wind: - (no air)");
        }
        ImGui::Text("Lat: %.4f", glm::degrees(latitude));
        ImGui::Text("Lon: %.4f", glm::degrees(longitude));
        ImGui::Text(" Pt: %.2f", glm::degrees(pitch));
        ImGui::Text("  R: %.2f", glm::degrees(roll));
        ImGui::Text("Hdg: %.2f", glm::degrees(yaw));
        /* No Prg/Rtg here: the AIR-relative prograde is a reference-frame question, printed
           as Prg (air)/Rtg (air) in the Game Debug window; [surfinfo]'s aprg= carries it
           whether the window is open or not (#498). */
        /* AoA: the AIRFRAME's attitude reading (drag.h AeroFrame), not what any one surface
           feels -- each part works out its own alpha from its mount and the flow at its own
           offset (#453, #483). Same number --drag-log prints; none outside an atmosphere. */
        if(ship->lastDragAlphaValid) {
            ImGui::Text("AoA: %.2f", glm::degrees(ship->lastDragAlpha));
        } else {
            ImGui::Text("AoA: -");
        }
    });

    /* --info-log: the quantities ORBITAL and SURFACE display plus the energy the
       DEBUG window shows, raw SI (the instrument-log convention in fmt.h that e2e
       CHECK parses). Independent of whether the windows are open. */
    if(args.info_log && ship) {
        const Uint32 now_ms = g.logClockMs();
        if(g.logDue(kGateInfo, now_ms, g.orbit_log_interval_ms)) {
            const TerrainBody *b = ship->m_parent;
            const double altAsl = view.alt_asl;
            const PoseSituation ps = poseSituation(
                b, glm::normalize(glm::vec3(view.surf_pos)), altAsl,
                ship->isGrounded());
            const char *bme = (ps.biome != Biome::None)
                ? biomeName(ps.biome) : "-";
            // lan/lpe in the map's plane, labelled with it (#171).
            char lan_s[32], lpe_s[32];
            if(view.plane.node_ok && view.plane.lon_ok) { snprintf(lan_s, sizeof lan_s, "%.6g deg", glm::degrees(view.plane.lan)); }
            else { snprintf(lan_s, sizeof lan_s, "-"); }
            if(view.plane.lpe_ok) { snprintf(lpe_s, sizeof lpe_s, "%.6g deg", glm::degrees(view.plane.lpe)); }
            else { snprintf(lpe_s, sizeof lpe_s, "-"); }
            /* prg/rtg: nose to the CONIC's prograde/retrograde, exactly where the HUD
               billboards exist (#870). Dashed when prograde_ok is false: a parked hull's
               conic speed is contact-solver residue, and glm::angle against a zeroed
               vel_dir answers 90 deg rather than NaN, so the flag is the only honest test. */
            char prg_s[32], rtg_s[32];
            const int prg_n = view.prograde_ok
                ? snprintf(prg_s, sizeof prg_s, "%.6g deg",
                           glm::degrees(glm::angle(facing_dir, vel_dir)))
                : snprintf(prg_s, sizeof prg_s, "-");
            const int rtg_n = view.prograde_ok
                ? snprintf(rtg_s, sizeof rtg_s, "%.6g deg",
                           glm::degrees(glm::angle(facing_dir, -vel_dir)))
                : snprintf(rtg_s, sizeof rtg_s, "-");
            assert(prg_n > 0 && prg_n < (int)sizeof prg_s);
            assert(rtg_n > 0 && rtg_n < (int)sizeof rtg_s);
            /* _r apsides are RADII from the focus, _asl ones HEIGHTS above mean sea
               level (#404). An OPEN conic's apo_* keys print "-", not a -1 sentinel:
               two dumps of one orbit must not disagree about "no apoapsis". */
            const double sea_r = b->seaLevelRadius();
            char apo_s[96];
            if(o.traj == TrajectoryClass::Elliptic) {
                const int n = snprintf(apo_s, sizeof apo_s,
                                       "apo_r=%.6g m apo_asl=%.6g m apo_t=%.6g s",
                                       o.apoapsis_r, apoapsisAsl(o, sea_r),
                                       o.time_to_apo);
                assert(n > 0 && n < (int)sizeof apo_s);
            } else {
                snprintf(apo_s, sizeof apo_s, "apo_r=- apo_asl=- apo_t=-");
            }
            printf("[orbinfo] t=%.1fs body=\"%s\" vel=%.6g m/s r=%.6g m "
                   "%s peri_r=%.6g m peri_asl=%.6g m peri_t=%.6g s "
                   "period=%.6g s inc=%.6g deg ecc=%.6g sma=%.6g m "
                   "plane=%s lan=%s lpe=%s prg=%s rtg=%s "
                   "energy=%.6g J/kg\n",
                   time, b->name.c_str(), speed, distance,
                   apo_s,
                   o.periapsis_r, periapsisAsl(o, sea_r), o.time_to_peri,
                   o.period, glm::degrees(view.plane.inc), o.ecc, o.semi_major,
                   refPlaneName(view.ref_plane.mode), lan_s, lpe_s,
                   prg_s, rtg_s,
                   o.energy);
            /* aoa: the airframe's attitude reading (see the SURFACE window). "-" when
               there is no flow to have an angle to, like [orbinfo]'s apo_*. */
            char aoa_s[32];
            const int aoa_n = ship->lastDragAlphaValid
                ? snprintf(aoa_s, sizeof aoa_s, "%.6g deg",
                           glm::degrees(ship->lastDragAlpha))
                : snprintf(aoa_s, sizeof aoa_s, "-");
            assert(aoa_n > 0 && aoa_n < (int)sizeof aoa_s);
            /* #450: beta=, the yaw-plane half of the pair, dashed one test STRICTER than
               aoa=: a flow along the hull's up axis has no yaw however fast (#787). It keys
               the silhouette cache alongside aoa (#463); past +-75 deg the cache refuses
               the direction, so a dashed beta there costs no billing. */
            char beta_s[32];
            const int beta_n = ship->lastDragBetaValid
                ? snprintf(beta_s, sizeof beta_s, "%.6g deg",
                           glm::degrees(ship->lastDragBeta))
                : snprintf(beta_s, sizeof beta_s, "-");
            assert(beta_n > 0 && beta_n < (int)sizeof beta_s);
            /* #498: aprg= is the nose to AIR-relative prograde (the Game Debug window's
               Prg (air)), dashed on the same flow-floor test as aoa=/beta=; prg= is the
               CONIC's. Together the two keys are the gap this issue is about. */
            char aprg_s[32];
            const int aprg_n = view.air_dir_valid
                ? snprintf(aprg_s, sizeof aprg_s, "%.6g deg",
                           glm::degrees(glm::angle(facing_dir, view.air_dir)))
                : snprintf(aprg_s, sizeof aprg_s, "-");
            assert(aprg_n > 0 && aprg_n < (int)sizeof aprg_s);
            /* #499: cla/sm are the SURFACE window's stability pair. Dash cla with no air
               to have a lift slope in; dash sm ALONE when the surfaces stop agreeing --
               the same rule drag.h::LiftSlopeSum::usable applies, for the same reason
               (#454). */
            char cla_s[32], sm_s[32];
            const int cla_n = ship->lastDragRho > 0.0
                ? snprintf(cla_s, sizeof cla_s, "%.6g m2/rad", ship->lastLiftSlope)
                : snprintf(cla_s, sizeof cla_s, "-");
            const int sm_n = (ship->lastDragRho > 0.0 && ship->lastStaticValid)
                ? snprintf(sm_s, sizeof sm_s, "%.6g m", ship->lastStaticMargin)
                : snprintf(sm_s, sizeof sm_s, "-");
            assert(cla_n > 0 && cla_n < (int)sizeof cla_s);
            assert(sm_n > 0 && sm_n < (int)sizeof sm_s);
            /* #717: tas= is |airRelativeVel|, hs= the GROUND speed -- the split
               flight/688 pins. wind_east/north= are the table at THIS hull's alt_asl;
               dashed with no wind (0 would claim calm); wind_up= prints though every
               table answers 0 (#767). Above the air all dash (#788), on airDensity's test. */
            char tas_s[32], we_s[32], wn_s[32], wu_s[32];
            const int tas_n = view.air_dir_valid
                ? snprintf(tas_s, sizeof tas_s, "%.6g m/s", glm::length(view.air_vel))
                : snprintf(tas_s, sizeof tas_s, "-");
            assert(tas_n > 0 && tas_n < (int)sizeof tas_s);
            if(b->surface.atmosphere.has_wind()
               && airDensity(dragAtm(b->surface.atmosphere, *b), altAsl) > 0.0) {
                const glm::dvec3 wnd = windAt(b->surface.atmosphere.wind, altAsl,
                                              glm::degrees(latitude),
                                              glm::degrees(longitude));
                const int we_n = snprintf(we_s, sizeof we_s, "%.6g m/s", wnd.x);
                const int wn_n = snprintf(wn_s, sizeof wn_s, "%.6g m/s", wnd.y);
                const int wu_n = snprintf(wu_s, sizeof wu_s, "%.6g m/s", wnd.z);
                assert(we_n > 0 && we_n < (int)sizeof we_s);
                assert(wn_n > 0 && wn_n < (int)sizeof wn_s);
                assert(wu_n > 0 && wu_n < (int)sizeof wu_s);
            } else {
                snprintf(we_s, sizeof we_s, "-");
                snprintf(wn_s, sizeof wn_s, "-");
                snprintf(wu_s, sizeof wu_s, "-");
            }
            printf("[surfinfo] t=%.1fs "
                   "alt_agl=%.6g m alt_asl=%.6g m "
                   "vs=%.6g m/s hs=%.6g m/s lat=%.8g deg lon=%.8g deg "
                   "pitch=%.6g deg roll=%.6g deg hdg=%.6g deg aprg=%s aoa=%s beta=%s "
                   "cla=%s sm=%s tas=%s wind_east=%s wind_north=%s wind_up=%s "
                   "acc=%.6g m/s2 "
                   "body=\"%s\" bme=\"%s\" sit=\"%s\"\n",
                   time,
                   view.alt_agl,
                   altAsl,
                   ver_speed, hor_speed2,
                   glm::degrees(latitude), glm::degrees(longitude),
                   glm::degrees(pitch), glm::degrees(roll), glm::degrees(yaw),
                   aprg_s, aoa_s, beta_s, cla_s, sm_s, tas_s, we_s, wn_s, wu_s,
                   ship->feltAccel(), b->name.c_str(), bme,
                   situationName(ps.situation));
            fflush(stdout);
        }
    }

    drawWin(g, W_ShipList, [&] {
    // Buttons (natural width) + SameLine: a full-width Selectable in this auto-resize
    // window would push the "x" off the line.
    /* Walked by index because a row's "x" erases from the live list; the loop
       stops the moment a row really goes away, so no index is reused. */
    bool removed = false;
    for(size_t i = 0; i < vehicles.size() && !removed; i++) {
        Vehicle *v = vehicles[i];
        const bool active = (v == ship);
        ImGui::PushID((void*)v);
        /* Every row is a controllable vessel: a seated kerbal is a seat on its
           capsule's Part (part.h), not a vehicle. */
        if(active) {
            ImGui::PushStyleColor(ImGuiCol_Button,
                                 ImVec4(0.30f, 0.45f, 0.70f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                 ImVec4(0.35f, 0.50f, 0.75f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                                 ImVec4(0.40f, 0.55f, 0.80f, 1.0f));
        }
        if(ImGui::Button(v->displayName().c_str())) {
            g.select_vehicle(v);
        }
        if(active) {
            ImGui::PopStyleColor(3);
        }
        // A walking kerbal is selectable but not deletable
        // (ui_remove_vehicle refuses it): no "x".
        if(!v->isEva()) {
            ImGui::SameLine();
            // The "##rm_<name>" suffix is invisible but makes the row addressable by
            // --ui-click; if it ever truncated, two rows would share an imgui id and
            // --ui-click would report the label as ambiguous.
            char rm_id[256];
            snprintf(rm_id, sizeof(rm_id), "x##rm_%s", v->displayName().c_str());
            if(ImGui::SmallButton(rm_id)) {
                /* Stop iterating only when a row really went away. A refusal
                   (a capsule with its own crew aboard still gets an "x")
                   toasts and leaves the list intact, so breaking there
                   would drop the rest of the list for one frame. */
                removed = g.ui_remove_vehicle(v);
            }
        }
        ImGui::PopID();
    }
    ImGui::Separator();
    ImGui::Text("click name - select    x - remove (not crew)");
    });

    drawWin(g, W_VesselInfo, [&] {
        ImGui::Text("Ship: %s", ship->displayName().c_str());
        ImGui::Text("Stage: %d / %d",
                    ship->activeStage(), ship->numStages());
        /* Mass, produced and available thrust are each a walk over every part, and
           this window prints all three plus the TWR ratios -- taken once and handed
           down (#384). Above the interactive rows: nothing in this frame can change
           the hull between here and the ratio rows. */
        const double massNow = ship->getMass();
        ImGui::Text("Mass: %.3fkg", massNow);
        /* #948: the staged plan for what is still aboard -- the same burn model the
           VAB's Staging window runs, seeded from the fuel and mass actually aboard.
           A plan, not a bank balance (#952). Only the TOTAL goes here (#969);
           per-stage detail is the staging window's job (#970). */
        const std::vector<StageRow> &srows = ship->stagedRows();
        double staged = 0.0;
        for(const StageRow &r : srows) { staged += r.deltaV; }
        ImGui::Text("Delta-v: %.1fm/s staged", staged);
        /* "Throttle", not "Thrust Util": the engine command value R/F ramp (0..1), not a
           utilisation ratio. */
        ImGui::Text("Throttle: %.0f%%", ship->throttle() * 100);
        if(!ship->gearParts.empty() || !ship->legParts.empty()) {
            /* The latch itself (#1305), above the brakes it gates: a hull flying
               gear-up has nothing to brake, and this is the row that tells a pilot
               why the O key is doing nothing. */
            const auto &gb = g.binds.perSlot[(size_t)Slot::GearStow];
            ImGui::Text("Gear: %s (%s)", ship->gearStowed ? "stowed" : "down",
                        gb.empty() ? "?" : bindLabel(gb[0]).c_str());
            const auto &bb = g.binds.perSlot[(size_t)Slot::Brakes];
            ImGui::Text("Brakes: %s (%s)", ship->brakesOn ? "on" : "off",
                        bb.empty() ? "?" : bindLabel(bb[0]).c_str());
        }
        /* Produced / available, the same current-over-full shape as the TWR row
           below it (#400): a coasting ship reads 0.00 here and 49984.00 there, which
           is what tells a builder the engine is fine and the throttle is not. */
        const double thrustNow = ship->producedThrust();
        const double thrustAvail = ship->availableThrust();
        ImGui::Text("Thrust: %.2f/%.2fN", thrustNow, thrustAvail);
        ImGui::Text("Current TWR: %.2f/%.2f", ship->getTWR(thrustNow, massNow),
                    ship->getFullThrustTWR(thrustAvail, massNow));
        ImGui::Text("Max TWR: %.2f", ship->getMaxTWR(thrustAvail, massNow));
        /* The per-axis actuator anatomy lives in the Game Debug window (#426, #572,
           #599); what a pilot reads flying is whether the hull turns. */
        uiText("Angular rate: %.2fdeg/s",
               glm::degrees(glm::length(ship->hullAngVel())));
    });
    /* #649: SYSTEMS -- what is on, what it bills, and what flipping a switch would give
       up: the only place attitudeAuthorityHardware() is asked, a different question
       from Vessel Info's (is the hull turning) and Game Debug's (what is spent). */
    drawWin(g, W_Systems, [&] {
        double gen = 0.0, constDraw = 0.0, charge = 0.0, capacity = 0.0;
        ship->getPower(&gen, &constDraw, &charge, &capacity);
        ImGui::Text("Power");
        /* The test powerTick itself runs (Vehicle::ecSystemPresent): a hull with no
           generator, no constant draw and no store has no EC system at all -- say that
           instead of printing zeroes that read like a fault. The aperture goes in as
           hardware: gen here holds the hull's LAST star sample, so a panel-only hull
           would answer this differently at night than at noon (#1050). */
        if(!Vehicle::ecSystemPresent(gen, constDraw, capacity, ship->solarApertureM2())) {
            uiText("No EC system -- nothing to pay, nothing to cut");
        } else {
            // Active draw: attitude actuators while a command is live. Since #648 that
            // sum is what the drums DELIVERED, not what they are rated; "actuators" not
            // "wheels" because the bill follows the authority spent, not the part (#596).
            const double activeDraw = ship->wheelDrawWatts();
            /* #659: the net is READ from powerTick's record, not re-added -- a second
               arithmetic of the bill is what #575 prevents. The term rows below stay
               independent live reads: the CHECK comparing them is the drift detector.
               A stopped world still gets a fresh zero-length record. */
            const double net = ship->netPowerW();
            /* Every row below is uiText, not ImGui::Text, so the harness can read the
               figures off the screen (#601). The Status row pays for its channel with a
               style-stack push instead of TextColored. */
            /* Status names the door that closed, not a diagnosis: ecPowersWheels() is the
               EC half of the WHEELS door, so "uncontrolled" would be a claim this row
               cannot make -- a hull with no EC still turns on gimbals and fins. */
            if(ship->ecPowersWheels()) {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.30f, 0.85f, 0.30f, 1.0f));
                uiText("Status:     POWERED");
            } else {
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.90f, 0.30f, 0.30f, 1.0f));
                uiText("Status:     NO EC -- wheels cut");
            }
            ImGui::PopStyleColor();
            uiText("Net:        %+.1f W   (%s)",
                   net, net >= 0.0 ? "charging" : "draining");
            uiText("Charge:     %.1f / %.1f Wh", charge, capacity);
            uiText("Generation: %.1f W", gen);
            /* Solar sits inside that total. Print it apart, or a panelled hull at
               midnight -- where the total is honest and the panels are simply dark --
               reads like a fault (#1050). Only asked when the hull carries panels. */
            if(const double ap = ship->solarApertureM2(); ap > 0.0) {
                uiText("  solar part: %.1f W  (%.1f m^2)", ship->solarGenW(), ap);
            }
            uiText("Const draw: %.1f W   (life support)", constDraw);
            uiText("Active:     %.1f W   (actuators, while commanding)",
                   activeDraw);
            /* #896: TIME, not watts -- how many hours this store lasts at this balance.
               Derived from the Net row so hours and watts cannot disagree (#659). NOT the
               VAB's rest-drain estimate. A level or charging balance prints a dash; the
               -1.0 W floor stops a sub-watt drain printing "4000.0 h". */
            char aboard_txt[32];
            if(net < -1.0) {
                /* charge is Wh and net is W, so the quotient is already hours. */
                snprintf(aboard_txt, sizeof aboard_txt, "%.1f h", charge / -net);
            } else {
                snprintf(aboard_txt, sizeof aboard_txt, "-");
            }
            uiText("Aboard:     %s   (this balance)", aboard_txt);
        }

        ImGui::Separator();
        ImGui::Text("Control");
        /* The switches are ORDERS, not forces: fine to flip paused or on rails. Each closes
           a DOOR in the capability model (no rows emitted; laws, slew and Vessel Info see
           the same smaller answer, #425 D-2). The aero door cuts the STEERING command, not
           the plate -- a trimmed plate keeps flying the hull with the switch off. */
        const Vehicle::AttitudeAuthority hw = ship->attitudeAuthorityHardware();
        const glm::dmat3 ax = ship->attitudeBasis();
        bool wheels = ship->wheels_enabled;
        if(ImGui::Checkbox("Reaction wheels", &wheels)) { ship->wheels_enabled = wheels; }
        if(hw.wheels.empty()) {
            /* Hardware mode leaves one reason for an empty wheel set (the row builder
               drops the door's enable half, never the power half), so the door names it.
               Nouns match the checkbox above on purpose. */
            uiText("  %-3s  %s", ship->wheels_enabled ? "on" : "off",
                   ship->ecPowersWheels() ? "no reaction wheels on this hull"
                                          : "no EC power to spend");
        } else {
            // The state, then what the group is worth (hardware value; where it is
            // spent live is in Vessel Info and Game Debug).
            const std::array<double, 3> hwv = actuatorRpY(hw.wheels, ax);
            uiText("  %-3s  %.0f / %.0f / %.0f N m (R/P/Y)",
                   ship->wheels_enabled ? "on" : "off", hwv[0], hwv[1], hwv[2]);
        }
        bool fins = ship->surfaces_enabled;
        if(ImGui::Checkbox("Aero surfaces", &fins)) { ship->surfaces_enabled = fins; }
        if(hw.surfaces.empty()) {
            /* Two empty answers: hasSurfaces is the BUILD fact (recorded whatever the
               gate decided, #649); empty WITH plates is the summary row for everything
               that makes a plate worth nothing this substep (#495). It does NOT blame
               the switch -- the hardware question ignores it. */
            uiText("  %-3s  %s", ship->surfaces_enabled ? "on" : "off",
                   hw.hasSurfaces ? "nothing to push against"
                                  : "no aero surfaces on this hull");
        } else {
            const std::array<double, 3> hwv = actuatorRpY(hw.surfaces, ax);
            uiText("  %-3s  %.0f / %.0f / %.0f N m (R/P/Y)",
                   ship->surfaces_enabled ? "on" : "off", hwv[0], hwv[1], hwv[2]);
        }
        bool ring = ship->rcs_attitude_enabled;
        if(ImGui::Checkbox("RCS thrusters", &ring)) { ship->rcs_attitude_enabled = ring; }
        if(hw.rcs.empty()) {
            /* The same two empties as the fins, one level up: no pods is a build fact
               (hasRcs), pods with nothing to burn is a flight fact. Never blames the
               switch; an empty ring can ALSO mean every bell levers nothing. */
            uiText("  %-3s  %s", ship->rcs_attitude_enabled ? "on" : "off",
                   hw.hasRcs ? "no hydrazine for them to burn"
                             : "no thruster pods on this hull");
        } else {
            const std::array<double, 3> hwv = actuatorRpY(hw.rcs, ax);
            uiText("  %-3s  %.0f / %.0f / %.0f N m (R/P/Y)",
                   ship->rcs_attitude_enabled ? "on" : "off", hwv[0], hwv[1], hwv[2]);
        }
        /* How much of the ring this hull may spend on POINTING (#1124), riding the
           leftover the translation keys leave (#595). Unlike #678's SAS dial it dims
           the manual stick too. A poisoned field SHOWS 100 % here while the sim reads
           zero authority -- main.cpp and save.h refuse that value at the door. */
        double a = ship->rcs_attitude_frac;
        float apct = (a >= 0.0 && a <= 1.0) ? (float)a * 100.0f : 100.0f;
        if(ImGui::SliderFloat("RCS attitude limit", &apct, 0.0f, 100.0f, "%.0f %%")) {
            ship->rcs_attitude_frac = (double)std::lroundf(apct) / 100.0;
        }
        /* How hard the RCS KEYS may shove this hull (#1067) -- a different door from the
           pointing limit above; dialing the keys DOWN makes pointing stronger (#595). A
           FRACTION not newtons: the ceiling is per-direction (#1119). Nozzles keep their
           ratings; only rcsPlan's demand shrinks. 0 turns the keys off. */
        /* The widget is PERCENT (the player's question), the field a fraction (what rcsPlan
           multiplies). SliderFloat formats the value it is handed: a 0..1 range wearing
           "%.0f %%" prints 0 % and 1 %, so the dial runs 0..100 and divides on the way in.
           std::clamp does NOT reject NaN; a broken field reads as FULL authority, not 0 %. */
        double f = ship->rcs_thrust_frac;
        float pct = (f >= 0.0 && f <= 1.0) ? (float)f * 100.0f : 100.0f;
        if(ImGui::SliderFloat("RCS translation limit", &pct, 0.0f, 100.0f, "%.0f %%")) {
            /* This imgui has no step argument, so the snap to whole percent lives
               here: the figure printed on the slider is the figure rcsPlan uses. */
            ship->rcs_thrust_frac = (double)std::lroundf(pct) / 100.0;
        }
        /* #1164: Alt's precision dim is a key held RIGHT NOW, not a setting, so this
           line only exists while the key is held. Name it from the slot's bindings:
           the line is rebindable, and a readout naming the wrong key is one players
           stop trusting. */
        if(ship->precisionDim() != 1.0) {
            const auto &pd = g.binds.perSlot[(size_t)Slot::PrecisionDim];
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f),
                               "%s held: RCS at %.0f %% of both limits above",
                               pd.empty() ? "Precision key" : bindLabel(pd[0]).c_str(),
                               ship->precisionDim() * 100.0);
        }
        /* The fourth door (#768): the nozzles. It closes a DOOR in the capability model --
           attitudeAuthorityRows emits no TVC figures and the nozzles walk back to neutral
           instead of sticking. Thrust is untouched. The figure is a DISK, not a triple:
           a nozzle levers nothing about the stack (#425), so pitch and yaw share one. */
        bool tvc = ship->tvc_enabled;
        if(ImGui::Checkbox("Thrust vectoring", &tvc)) { ship->tvc_enabled = tvc; }
        if(hw.tvcTorqueAvailable <= 0.0) {
            /* The same shape as the fins and the ring: hasGimbals is the BUILD fact, a
               zero figure with the fitting present is a FLIGHT fact (stage unlit, a JET
               where there is no air, or the one gimbal at the COM). The caption stays
               neutral because this row cannot tell the three apart. */
            uiText("  %-3s  %s", ship->tvc_enabled ? "on" : "off",
                   hw.hasGimbals ? "no thrust to vector with"
                                 : "no gimballed engines on this hull");
        } else {
            uiText("  %-3s  %.0f N m (pitch/yaw disk)",
                   ship->tvc_enabled ? "on" : "off", hw.tvcTorqueAvailable);
        }
        /* How fast an attitude LAW may swing this hull (#678) -- what the autopilot may
           ask, not the stick (#425). The top slot means UNLIMITED and stores 0 (storing
           10 would cap every hull); the floor is 0.5 deg/s because prograde/normal are
           moving aims -- a law slower than their drift follows with permanent lag. */
        static constexpr double kSasRateMin = 0.5;   // deg/s: see the drift above
        static constexpr double kSasRateMax = 10.0;  // deg/s == no ceiling
        float rate = ship->sas_turn_rate > 0.0
            ? (float)std::min(std::max(glm::degrees(ship->sas_turn_rate), kSasRateMin), kSasRateMax)
            : (float)kSasRateMax;
        if(ImGui::SliderFloat("SAS turn rate", &rate, (float)kSasRateMin, (float)kSasRateMax,
                              rate >= (float)kSasRateMax ? "unlimited" : "%.1f deg/s")) {
            ship->sas_turn_rate = rate >= (float)kSasRateMax ? 0.0 : glm::radians((double)rate);
        }
    });
    drawWin(g, W_Controls, [&] {
        ImGui::Text("Click rebind, then press a key (or Shift/Ctrl + key) to bind it.");
        /* Alt is off the menu: the matcher ignores it as a modifier so holding it leaves
           every plain flight key armed (#1164) -- a chord written with Alt would never
           fire, and settings_read drops such bindings. */
        ImGui::TextDisabled("Alt is reserved for the precision dim: rebind that row's key, "
                            "but Alt itself binds nothing.");
        ImGui::Spacing();
        const char *groupNames[(int)SlotGroup::GROUP_COUNT] = {
            "Game (one-shot)",
            "Flight (piloting)",
            "Camera (free mode)",
            "EVA (on foot)",
        };
        for(int gi = 0; gi < (int)SlotGroup::GROUP_COUNT; gi++) {
            const SlotGroup grp = (SlotGroup)gi;
            ImGui::Text("%s", groupNames[gi]);
            ImGui::Separator();
            for(size_t i = 0; i < (size_t)Slot::SLOT_COUNT; i++) {
                if(slotGroup((Slot)i) != grp) { continue; }
                // PushID keeps the row's imgui id stable across label edits.
                ImGui::PushID((int)i);
                const std::vector<KeyBind> &v = g.binds.perSlot[i];
                ImGui::AlignTextToFramePadding();
                ImGui::Text("%s", slotLabel((Slot)i));
                ImGui::SameLine(215.0f);
                /* Print EVERY key the slot backs: a row that hides one of two is a row
                   a player cannot trust (#1148). Modifier-side variants print as two
                   labels -- they ARE different keys. SameLine does not wrap, so wrap
                   at the column's width. uiText so the harness can pin the row (#601). */
                std::string shown;
                for(const KeyBind &b : v) {
                    if(!shown.empty()) { shown += " / "; }
                    shown += bindLabel(b);
                }
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.7f, 0.7f, 0.85f, 1.0f));
                ImGui::PushTextWrapPos(355.0f);   // 140px of column, 10px shy of the button
                uiText("%s", shown.empty() ? "(unbound)" : shown.c_str());
                ImGui::PopTextWrapPos();
                ImGui::PopStyleColor();
                ImGui::SameLine(365.0f);
                const bool capturing = (g.rebind_capture_slot == (int)i);
                /* The ## suffix is invisible but makes the row addressable: PushID
                   gives unique imgui ids, but --ui-click matches the LABEL, and every
                   bare "rebind"/"clear" was an ambiguous match (#165). slotName() is
                   the stable id settings.json stores, so case paths cannot rot. */
                const char *slot = slotName((Slot)i);
                assert(slot != nullptr);   // every i here is < SLOT_COUNT
                const std::string tag = slot;
                if(capturing) {
                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(1.0f, 0.6f, 0.2f, 1.0f));
                    if(ImGui::Button(("press a key...##" + tag).c_str(), ImVec2(120.0f, 0.0f))) {
                        g.rebind_capture_slot = -1;   // click again to cancel
                    }
                    ImGui::PopStyleColor();
                } else {
                    if(ImGui::Button(("rebind##" + tag).c_str(), ImVec2(120.0f, 0.0f))) {
                        g.rebind_capture_slot = (int)i;
                    }
                }
                ImGui::SameLine(0.0f, 6.0f);
                if(ImGui::Button(("clear##" + tag).c_str(), ImVec2(60.0f, 0.0f))) {
                    g.binds.perSlot[i].clear();
                }
                ImGui::PopID();
            }
        }
        ImGui::Spacing();
        if(ImGui::Button("Reset all to defaults", ImVec2(240.0f, 0.0f))) {
            g.binds.resetDefaults();
            g.rebind_capture_slot = -1;
        }
        ImGui::SameLine();
        if(ImGui::Button("Save", ImVec2(90.0f, 0.0f))) {
            if(g.save_settings()) {
                g.toast("Settings saved (settings.json)");
            } else {
                g.toast("Could not write settings.json");
            }
        }
        ImGui::Spacing();
        if(ImGui::Button("Back", ImVec2(240.0f, 0.0f))) {
            setWinOpen(W_Controls, false);
            g.rebind_capture_slot = -1;
        }
    });

    drawWin(g, W_Autopilot, [&] {
        // Click a mode to engage, click again to release. The RULE (mutually
        // exclusive, held until toggled) is Command's, not this window's: the Z/B
        // keys, --autopilot and an autopilot law all engage the same way (#424).
        auto toggle = [&](SlewMode m, const char *label) {
            const bool engaged = (ship->slewRequestMode() == m);
            if(engaged) {
                ImGui::PushStyleColor(ImGuiCol_Button,
                                     ImVec4(0.30f, 0.45f, 0.70f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                     ImVec4(0.35f, 0.50f, 0.75f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                                     ImVec4(0.40f, 0.55f, 0.80f, 1.0f));
            }
            if(ImGui::Button(label)) {
                ship->Command(ShipCmd(Sas, m), true);   // latch is state; tick.cpp gates the effect
                /* Read the state back rather than assuming the toggle went my way.
                   Toast it: an engaged autopilot keeps turning the ship with no key held, so it must
                   be visible outside this window (Z/B engage the same state). */
                g.toast("Autopilot: %s %s", label,
                        ship->slewRequestMode() == m ? "engaged" : "off");
            }
            if(engaged) {
                ImGui::PopStyleColor(3);
            }
        };
        toggle(SlewPrograde, "Prograde");
        toggle(SlewRetrograde, "Retrograde");
        toggle(SlewRadialOut, "Radial-out");
        toggle(SlewRadialIn, "Radial-in");
        toggle(SlewNormal, "Normal");
        toggle(SlewAntiNormal, "Anti-normal");
        /* The air pair (#498): the same hold against the AIR. view.air_dir_valid is
           render.cpp's own answer (air at the COM AND an airspeed at least
           kAoAFlowFloor) -- a density-only test would call this row live on a parked
           hull where the latch refuses and the marker is not drawn. */
        toggle(SlewAirPrograde, "Air prograde");
        toggle(SlewAirRetrograde, "Air retrograde");
        if(!view.air_dir_valid) {
            ImGui::TextDisabled("No air or no airspeed: the air pair has no target here.");
        }
        ImGui::Spacing();
        toggle(SlewKillRot, "Kill rotation");

        /* The mission half (#612): a mission owns aim AND throttle, driven through
           the SlewFree latch which has no row above to light up -- hence one line.
           The checkbox only opens the window: a mission is a state of the SHIP, so
           closing this does not cancel one (unlike Target's "Compute transfer"). */
        ImGui::Separator();
        if(g.ascent) {
            const AscentLaw &law = *g.ascent;
            if(g.ascent_ship == ship) {
                /* why() stays empty until the law has something to say, and it is
                   the whole of a Failed verdict, so show it whenever it is set. */
                if(law.why()[0] != '\0') {
                    ImGui::Text("Ascent: %s -- %s", law.phaseName(), law.why());
                } else {
                    ImGui::Text("Ascent: %s", law.phaseName());
                }
            } else {
                /* The law follows the hull it was armed on: naming it is the
                   difference between "mine stopped" and "yours is flying" (#610). */
                ImGui::Text("Ascent: %s on '%s' -- not this ship", law.phaseName(),
                            g.ascent_ship->displayName().c_str());
            }
        } else {
            ImGui::Text("Ascent: idle");
        }
        bool gd_open = winOpen(W_Guidance);
        if(ImGui::Checkbox("Guidance", &gd_open)) {
            setWinOpen(W_Guidance, gd_open);
        }
    });
    drawGuidanceWindow(g);

    drawWin(g, W_Resources, [&] {
        // Aggregate across the active ship's parts; only types with capacity show.
        // Display order: fuels first, then life support (independent of enum order).
        static constexpr ResourceType resOrder[] = {
            ResourceType::Hydrogen, ResourceType::LOX, ResourceType::JetFuel,
            ResourceType::Hydrazine, ResourceType::EC, ResourceType::Oxygen,
            ResourceType::Water, ResourceType::Food
        };
        static_assert(sizeof(resOrder) / sizeof(resOrder[0]) == (int)ResourceType::Num,
                      "the Resources window must list every resource (#334)");
        static_assert([] {
            for(ResourceType a : resOrder) {
                int seen = 0;
                for(ResourceType b : resOrder) { if(a == b) { seen++; } }
                if(seen != 1) { return false; }   // listed twice: one bar, no warning
            }
            return true;
        }(), "the Resources window must list each resource once");
        for(ResourceType r : resOrder) {
            double cur = 0, cap = 0;
            for(Part *p : ship->parts) {
                cur += p->resources.current[(int)r];
                cap += p->capacityOf((int)r);
            }
            if(cap <= 0) { continue; }
            ImGui::ProgressBar((float)(cur / cap), ImVec2(-1, 0), resourceLabel(r));
        }
    });
}

/* One channel of a kerbal's complexion (crew.h) as an 8-bit byte. Rounds, not
   truncates: the framebuffer rounds too, so truncating prints a byte darker
   than the suit draws. */
static int shade8(float v) {
    return (int)(glm::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

/* The dot that makes a roster row read as a person: a seated or parked suit is
   never drawn (#359), so these rows are where who-is-who is legible. Four places
   draw one -- all fill and outline it the same way. The outline is neutral ink,
   not a darkened fill: the fills run most of the colour wheel (crew.cpp). */
static void shadeDot(ImDrawList *dl, const ImVec2 &c, float r,
                     const glm::vec3 &comp) {
    dl->AddCircleFilled(c, r, IM_COL32(shade8(comp.r), shade8(comp.g),
                                       shade8(comp.b), 255));
    dl->AddCircle(c, r, IM_COL32(18, 20, 24, 255), 0, 1.5f);
}

/* A suit's fully lit shade. Every kerbal suit wears a roster entry (#394), so
   the base green is only what a part that is NOT a person gets. */
static glm::vec3 suitComplexion(const Part *suit) {
    return (suit != nullptr && suit->kerbal != nullptr)
         ? suit->kerbal->complexion() : kKerbalBaseGreen;
}

/* One watts cell, ALWAYS 9 characters: "%6.1f" plus a 2-char unit, the decade
   chosen PER VALUE (#644: one unit under two readings printed a live 40 W as
   "0.0 kW"). The width stops words walking; the mono font makes it a column.
   Assert = domain claim: the field grows past ~1e13 W, the game's worst ~1e11. */
static const double kReadSec = 0.5;    // the part window's instrument cadence (#734)

static void wattCell(double w, char *cell, bool valid = true) {
    if(!valid) {
        /* The dash keeps the field's width, and it keeps it HERE: a hand-padded
           literal at a call site is a second, drifting source for the width
           (#1058/#1113/#1098). */
        snprintf(cell, 16, "%6s   ", "-");
    }
    else if(w >= 1e9) { snprintf(cell, 16, "%6.1f GW", w * 1e-9); }
    else if(w >= 1e6) { snprintf(cell, 16, "%6.1f MW", w * 1e-6); }
    else if(w >= 1e3) { snprintf(cell, 16, "%6.1f kW", w * 1e-3); }
    else { snprintf(cell, 16, "%6.1f W ", w); }
    assert(strlen(cell) == 9);
}

/* The Form row's visible-area cell width, in ONE place (#1113): a literal dash
   beside a literal format is how #1098's short dash happened. */
constexpr int kFormVisCellChars = 6;
static const char kFormVisDash[] = "------";
static_assert(sizeof(kFormVisDash) - 1 == kFormVisCellChars,
              "the Form vis dash must hold the live cell's width");
/* #1105's two crossflow cells, same discipline: one constant per cell, its dash
   static_asserted to it. That ties the DASH to the width but cannot bound a
   VALUE, so the print site asserts each cell's character count: `hides` is a
   percentage (0..100, five chars), `side` a CdA in m2 (six chars = 999.99). */
constexpr int kFormHideCellChars = 5;
static const char kFormHideDash[] = "-----";
static_assert(sizeof(kFormHideDash) - 1 == kFormHideCellChars,
              "the Form hides dash must hold the live cell's width");
constexpr int kFormSideCellChars = 6;
static const char kFormSideDash[] = "------";
static_assert(sizeof(kFormSideDash) - 1 == kFormSideCellChars,
              "the Form side dash must hold the live cell's width");

/* The part cards' flow and power rows, spelled ONCE so the live and gated-off
   branches cannot drift (#1113). flowOk=false is "no flow measured"; angleOk is
   #732's refused frame. The peak is ALWAYS a number: a dash there would mean
   "no answer", which the model cannot give -- zero is the answer. */
static int partFlowRow(char *row, size_t n, const char *tag, bool angleOk, double deg,
                       bool flowOk, double q, double mach) {
    char ang[8];
    formatAlphaDeg(ang, sizeof ang, angleOk, deg);
    if(!flowOk) {
        return snprintf(row, n, "%s: %*s deg  q:-   Mach -", tag, kAlphaCellChars, ang);
    }
    return snprintf(row, n, "%s: %*s deg  q=%.0f Pa  Mach %.2f",
                    tag, kAlphaCellChars, ang, q, mach);
}
static int partPowerRow(char *row, size_t n, bool curOk, double cur, double peak) {
    char cw[16], pw[16];
    wattCell(cur, cw, curOk);
    wattCell(peak, pw);
    return snprintf(row, n, "Drag power: %s (peak %s)", cw, pw);
}

/* One plain imgui window per part right-clicked in the 3D view (g.part_sels, opened
   by pickAt). Plain Begin/End -- user-placed popups, NOT slot-layout windows. Staging
   that drops the part leaves the entry stale (dropped, not re-pointed). */
void drawPartWindows(Game &g) {
    std::vector<Vehicle *> &vehicles = g.vehicles;
    for(int i = (int)g.part_sels.size() - 1; i >= 0; i--) {
        const size_t idx = (size_t)i;
        PartSel &live = g.part_sels[idx];
        Vehicle *ship = live.ship;
        if(live.part >= ship->parts.size()) {
            g.part_sels.erase(g.part_sels.begin() + idx);
            continue;
        }
        const size_t part = live.part;
        const PartDef *def = ship->parts[part]->def;

        // Catalog display_name; falls back to the machine id for older catalogs.
        const char *disp = def->label().c_str();

        /* The "##suffix" is a hidden window id unique per (ship, part): --ui-click
           matches labels and a bare one is ambiguous. Spawn dedups ship names, so
           the part index alone is unique -- but LOAD does not: a hand-authored
           save with two same-named ships merges their part windows (#315). */
        char name[256];
        snprintf(name, sizeof(name), "%s > %s##%zu",
                 ship->displayName().c_str(), disp, part);
        /* Placement, every frame rather than once: the size is unknown until
           auto-fit counts down, and the content CHANGES (rows appear and the
           window grows into neighbours or off the edge). A window whose Pos is
           not where we asked is the player's own -- we stop moving it. */
        ImGuiWindow *win = ImGui::FindWindowByName(name);
        const bool sized = win != nullptr && win->AutoFitFramesX <= 0
                        && win->AutoFitFramesY <= 0;
        if(sized) {
            live.winW = win->Size.x;
            live.winH = win->Size.y;
        }
        const float estw = 300.0f, esth = 300.0f, gap = 12.0f, step = 96.0f;
        const float resw = live.winW > 0 ? live.winW : estw;
        const float resh = live.winH > 0 ? live.winH : esth;
        const ImGuiViewport *vp = ImGui::GetMainViewport();
        const float xlo = (float)vp->WorkPos.x, ylo = (float)vp->WorkPos.y;
        const float xhiW = xlo + (float)vp->WorkSize.x;
        const float yhiW = ylo + (float)vp->WorkSize.y;
        /* Adjacent parts sit tens of px apart, so a second window lands on the
           first and buries its buttons: try the asked-for spot, then steps
           away, first that clears every other. Others are measured against
           where they WILL be this frame -- stepping into each other's moves is
           how a one-pass layout oscillates. */
        struct Rect { float x, y, w, h; };
        /* Collected once per window per frame, not inside the candidate loop:
           a user-moved rect costs a name rebuild plus FindWindowByName, and
           there are 12 candidates. Reused buffer: this runs every frame. */
        static std::vector<Rect> others;
        others.clear();
        for(const PartSel &other : g.part_sels) {
            if(&other == &live || !other.placed
               || other.part >= other.ship->parts.size()) { continue; }
            Rect r = {other.askX, other.askY,
                      other.winW > 0 ? other.winW : estw,
                      other.winH > 0 ? other.winH : esth};
            if(other.userMoved) {
                char oname[256];
                snprintf(oname, sizeof(oname), "%s > %s##%zu",
                         other.ship->displayName().c_str(),
                         other.ship->parts[other.part]->def->label().c_str(),
                         other.part);
                const ImGuiWindow *w = ImGui::FindWindowByName(oname);
                if(w == nullptr) { continue; }
                r = {w->Pos.x, w->Pos.y, w->Size.x, w->Size.y};
            }
            others.push_back(r);
        }
        auto clashes = [&](float cx, float cy, float cw, float ch) {
            for(const Rect &o : others) {
                if(cx < o.x + o.w && cx + cw > o.x && cy < o.y + o.h && cy + ch > o.y) {
                    return true;
                }
            }
            return false;
        };
        // Right first (the screen is wide and a part window is tall), then down,
        // then left. Falls through on the last candidate if none is clear.
        static const int kx[] = {0, 1, 2, 3, 4, 5, -1, -2, 0, 0, 0, 0};
        static const int ky[] = {0, 0, 0, 0, 0, 0,  0,  0, 1, 2, 3,-1};
        auto place = [&](float x0, float y0, float cw, float ch,
                         float &ox, float &oy) {
            /* A viewport smaller than the window leaves an empty clamp range
               (hi < lo is UB, and silently yields a negative coordinate), so keep
               the range non-empty: such a window just sits at the work origin. */
            const float xhi = std::max(xlo, xhiW - cw);
            const float yhi = std::max(ylo, yhiW - ch);
            ox = x0; oy = y0;
            for(int t = 0; t < 12; t++) {
                ox = std::clamp(x0 + (float)kx[t] * step, xlo, xhi);
                oy = std::clamp(y0 + (float)ky[t] * step, ylo, yhi);
                if(!clashes(ox, oy, cw, ch)) { return; }
            }
        };
        if(!live.placed) {
            // Open near the mouse (the part was picked there), flipping sides when there is no room.
            float x = (float)live.mx + gap;
            float y = (float)live.my + gap;
            if(x + resw > xhiW) { x = (float)live.mx - gap - resw; }
            if(y + resh > yhiW) { y = (float)live.my - gap - resh; }
            float px, py;
            place(std::max(x, xlo), std::max(y, ylo), resw, resh, px, py);
            ImGui::SetNextWindowPos(ImVec2(px, py), ImGuiCond_Appearing);
            live.askX = px;
            live.askY = py;
            live.placed = true;
        } else if(win != nullptr) {
            if(std::abs(win->Pos.x - live.askX) > 0.5f
               || std::abs(win->Pos.y - live.askY) > 0.5f) {
                live.userMoved = true;   // the player put it there; leave it be
            } else if(sized && (clashes(win->Pos.x, win->Pos.y, win->Size.x, win->Size.y)
                                || win->Pos.x + win->Size.x > xhiW
                                || win->Pos.y + win->Size.y > yhiW)) {
                // It grew into a neighbour, or hangs off the viewport: move it.
                float px, py;
                place(win->Pos.x, win->Pos.y, win->Size.x, win->Size.y, px, py);
                /* A window taller than the work area cannot be moved into fit:
                   only ask when the spot actually changed, or every frame pays
                   for a no-op. */
                if(std::abs(px - win->Pos.x) > 0.5f
                   || std::abs(py - win->Pos.y) > 0.5f) {
                    ImGui::SetNextWindowPos(ImVec2(px, py), ImGuiCond_Always);
                    live.askX = px;
                    live.askY = py;
                }
            }
        }
        /* From here a button can delete a vehicle, and dropPartWindowsFor erases
           from part_sels -- an erase SHIFTS what this index points at. The body
           below re-reads live.ship/live.part and compares them against the
           (ship, part) it resolved, instead of trusting the reference. */
        bool open = true;
            /* A successful pickup may have dropped an EARLIER part_sels entry, shifting what
               this loop indexes. */
            bool worldChanged = false;
        /* #1265: the undock button below is drawn where the port's other rows are, but the
           cut itself waits until the body is done -- it moves parts OUT of this hull's list,
           and every section under the port card indexes ship->parts[part]. */
        Part *undockHere = nullptr;
        /* AlwaysAutoResize is not cosmetic: imgui FREEZES the size after the first
           auto-fit, and the content outgrows it (Board/Store rows, findings). The
           overflow scrolls, but --ui-click cannot scroll -- a clipped row does not
           exist to it. Cost: no resize grip; the layout pass above positions them. */
        if(ImGui::Begin(name, &open, ImGuiWindowFlags_NoSavedSettings
                                   | ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::Text("Ship: %s", ship->displayName().c_str());
            ImGui::Text("Part #%zu  (stage %d)", part,
                        ship->parts[part]->stage);
            ImGui::Separator();
            if(!def->display_name.empty()) {
                ImGui::Text("ID: %s", def->name.c_str());
            }
            if(!def->type.empty()) {
                ImGui::Text("Type: %s", def->type.c_str());
            }
            /* effectiveMass: a capsule with crew shows body + crew, matching the ship HUD. */
            ImGui::Text("Mass: %.3fkg", ship->parts[part]->effectiveMass());
            drawPartPhysique(*def);
            for(int r = 0; r < (int)ResourceType::Num; r++) {
                if(def->capacity[(size_t)r] <= 0.0) { continue; }
                ImGui::Text("%s: %.1f%s/%.1f%s", resourceLabel((ResourceType)r),
                            ship->parts[part]->resources.current[r],
                            resourceUnit((ResourceType)r),
                            def->capacity[r],
                            resourceUnit((ResourceType)r));
            }
            /* THE ENGINE ANSWERING FOR ITSELF (#1207): the figures the drain's own
               jetEngine call left behind (Part::jetArmed*), so card and fuel gauge cannot
               disagree; the last field names the ceiling that won. Dashes until asked --
               an invented answer would be a prediction. The mouth row is the silhouette's
               share of the shadow; the law still meters the authored mouth. */
            if(def->jet) {
                const Part *jp = ship->parts[part];
                if(jp->jetArmedBound != 0) {
                    uiText("Jet (last armed): %.2fkN, %.3fkg/s fuel, %.1fkg/s air,"
                           " wake %.0fm/s -- bound by %s",
                           jp->jetArmedThrust / 1000.0, jp->jetArmedBurn, jp->jetArmedAir,
                           jp->jetArmedWake, jetBoundName(jp->jetArmedBound));
                } else {
                    uiText("Jet (last armed): never asked -- no drain tick yet");
                }
                uiText("Mouth: %.2fm2 authored, %.0f%% of it reaching the flow",
                       def->jet_intake_area, 100.0 * jp->jetMouthFrac);
            }
            // --- aerodynamic surface (this part lifts, steers, or both) --------
            /* #497: the AoA row belongs to EVERY surface with one; deflection and trim
               stay steering-only (a wing has no travel). TRIM (#492) is the standing
               command when the stick is free -- the same number on both halves of a
               mirrored pair; the law resolves the sign per instance (controlCommandFrac). */
            if(def->lift_area > 0.0 || def->isControlSurface()) {
                ImGui::Separator();
                if(def->isControlSurface()) {
                    ImGui::Text("Control surface: %s",
                                controlAxisName(def->control_axis));
                    ImGui::Text("Defl: %+.1f deg",
                                glm::degrees(ship->parts[part]->controlDefl));
                } else {
                    /* The area the law bills: a wing's is its whole planform, a fin's
                       half its own (#478). */
                    ImGui::Text("Lifting surface: %.2f m2", def->lift_area);
                }
                /* THE FLOW AND WATTS ROWS at 2 Hz (#734): an instrument's cadence -- read,
                   not steered by. What publishes is the WORST-LOADED FRAME as one sample
                   (a plain 2 Hz sample aliases a 3-4 Hz pitch mode, #680); q/Mach/AoA ride
                   it. Display-side only -- the model's peak is the record. The hold dies
                   with its gate: a sticky readout is #730's rails bug in a new place. */
                const Part *sp = ship->parts[part];
                if(sp->aeroValid) {
                    /* >=, not >: with a strict greater-than the hold never seeds on a
                       wing that bills nothing, and the publish would print an angle from
                       nothing held. The maximum still wins, so the rule is untouched. */
                    if(sp->aeroDragWatts >= live.holdWatts) {
                        live.holdWatts = sp->aeroDragWatts;
                        live.holdQ = sp->aeroQ;
                        live.holdMach = sp->aeroMach;
                        live.holdAlpha = sp->aeroAlphaDeg;
                        live.holdAngleOk = sp->aeroAngleValid;
                    }
                    if(ImGui::GetTime() >= live.nextRead) {
                        live.nextRead = ImGui::GetTime() + kReadSec;
                        /* Mach is THIS surface's own (#483's flow at its mount): a rotating
                           airframe puts its two wings in different regimes, and this number
                           corrects the slope and bills the wave drag (#543). The dash is
                           #732's: a broadside plate has no lift frame -- 0.0 deg invented. */
                        const int row_n = partFlowRow(
                            live.flowRow, sizeof live.flowRow, "AoA",
                            live.holdAngleOk, (double)live.holdAlpha,
                            true, live.holdQ, live.holdMach);
                        assert(row_n > 0 && row_n < (int)sizeof live.flowRow);
                        /* The watts the air takes off this surface (#730): form drag plus
                           the induced price of its lift -- not a temperature. The peak is
                           the worst substep since the ship last went on rails (the rails
                           clear is the ONLY clear), so it reads >= the held figure. */
                        const int wrow_n = partPowerRow(live.wattsRow, sizeof live.wattsRow,
                                                        true, live.holdWatts,
                                                        sp->aeroDragWattsPeak);
                        assert(wrow_n > 0 && wrow_n < (int)sizeof live.wattsRow);
                        live.holdWatts = 0.0;
                    }
                    uiText("%s", live.flowRow);
                    uiText("%s", live.wattsRow);
                } else {
                    live.holdWatts = 0.0;
                    live.nextRead = 0.0;
                    /* No flow to have an angle at, so every field dashes -- but the SAME
                       two rows as the live block (row count is layout, #1113), cells from
                       the same helpers (#1058). The peak keeps its number: 0.0 W is honest. */
                    const int rn = partFlowRow(live.flowRow, sizeof live.flowRow,
                                               "AoA", false, 0.0, false, 0.0, 0.0);
                    assert(rn > 0 && rn < (int)sizeof live.flowRow);
                    const int wn = partPowerRow(live.wattsRow, sizeof live.wattsRow,
                                                false, 0.0, sp->aeroDragWattsPeak);
                    assert(wn > 0 && wn < (int)sizeof live.wattsRow);
                    uiText("%s", live.flowRow);
                    uiText("%s", live.wattsRow);
                }
                if(def->isControlSurface()) {
                    /* The slider's range is NOT the clamp: Ctrl+click typing is unclamped
                       without AlwaysClamp, and the float cast can sit a hair above. Both
                       reach the law and the save, so it goes through clampTrim. */
                    const double limit = glm::degrees(def->max_deflection);
                    float trim = (float)ship->parts[part]->trimDeg;
                    if(ImGui::SliderFloat("Trim", &trim, -(float)limit, (float)limit,
                                          "%+.1f deg", ImGuiSliderFlags_AlwaysClamp)) {
                        ship->parts[part]->trimDeg = def->clampTrim((double)trim);
                    }
                }
            }
            // --- hull form drag (this part is body: it pays inside the ship's bill) --
            /* #1090: this part's VISIBLE CREDIT in the ship's form-drag bill -- not its
               own projection; a sheltered part's credit is exactly zero. Same 2 Hz as
               the surface rows, but the worst-frame window lives on the HULL
               (Vehicle::hflow, #1114). Gate mirrors the law's skip list: no hull
               vertices, no row. */
            if(!isAeroSurface(def->lift_area, def->control_area)
               && ship->parts[part]->body != nullptr
               && !ship->parts[part]->body->hullVerts.empty()) {
                ImGui::Separator();
                const Part *hp = ship->parts[part];
                /* lastDragAlphaValid is the ship's "this bill had a flow" flag; onRails
                   rides beside it because no aero pass runs there -- a live gate over
                   dead fields is the stale-figure bug #730 caught. Dashes, never missing
                   fields: the same three rows print gated off (#1098 family). */
                if(ship->lastDragAlphaValid && !ship->onRails) {
                    /* #1114: ONE sample per HULL, on Vehicle::hflow -- card-local holds
                       printed two q's for one hull, and a card opened mid-window can
                       never see earlier frames. The first body card drawn in a frame
                       advances the window; every card prints the SAME published sample.
                       Frame-sampled, so #734's warp caveat applies; a sheltered part's
                       own worst lives in its peak cell. */
                    Vehicle::HullFlowPub &hf = ship->hflow;
                    const unsigned long long frame =
                        (unsigned long long)ImGui::GetFrameCount();
                    const size_t nparts = ship->parts.size();
                    if(hf.updFrame != frame) {
                        hf.updFrame = frame;
                        if(hf.winVis.size() != nparts) {
                            /* A pickup or separation changed the hull: a
                               half-window of the OLD geometry is not a sample
                               of this one, so the WHOLE window starts over. */
                            hf = Vehicle::HullFlowPub{};
                            hf.updFrame = frame;
                            hf.winVis.assign(nparts, 0.0);
                            hf.winCdA.assign(nparts, 0.0);
                            hf.winWatts.assign(nparts, 0.0);
                            hf.winSideRefused.assign(nparts, 0.0);
                            hf.winSideCdA.assign(nparts, 0.0);
                        }
                        if(ship->lastFormWatts >= hf.worstW) {
                            hf.worstW = ship->lastFormWatts;
                            hf.worstAlpha = ship->lastDragAlpha;
                            hf.worstQ = ship->lastFormQ;
                            hf.worstMach = ship->lastFormMach;
                            for(size_t k = 0; k < nparts; k++) {
                                hf.winVis[k] = ship->parts[k]->formVis;
                                hf.winCdA[k] = ship->parts[k]->formCdA;
                                hf.winWatts[k] = ship->parts[k]->formDragWatts;
                                hf.winSideRefused[k] = ship->parts[k]->sideRefused;
                                hf.winSideCdA[k] = ship->parts[k]->sideCdA;
                            }
                        }
                        if(ImGui::GetTime() >= hf.nextRead || hf.pubVis.size() != nparts) {
                            hf.nextRead = std::floor(ImGui::GetTime() / kReadSec)
                                          * kReadSec + kReadSec;
                            std::swap(hf.winVis, hf.pubVis);
                            std::swap(hf.winCdA, hf.pubCdA);
                            std::swap(hf.winWatts, hf.pubWatts);
                            std::swap(hf.winSideRefused, hf.pubSideRefused);
                            std::swap(hf.winSideCdA, hf.pubSideCdA);
                            hf.pubAlpha = hf.worstAlpha;
                            hf.pubQ = hf.worstQ;
                            hf.pubMach = hf.worstMach;
                            hf.worstW = 0.0;   // the window starts over with the publish
                        }
                    }
                    /* The prints below index five vectors by `part`, sized to THIS
                       hull by the publish or a geometry reset: asserted, not assumed. */
                    assert(hf.pubVis.size() == nparts && hf.pubCdA.size() == nparts
                           && hf.pubWatts.size() == nparts
                           && hf.pubSideRefused.size() == nparts
                           && hf.pubSideCdA.size() == nparts);
                    /* cd is the credit over its own area; a fully sheltered part has
                       neither, so it DASHES rather than inventing a 0.00 for air
                       that never reached it. Fixed cells (#1058). */
                    char cdCell[6];
                    if(hf.pubVis[part] > 1e-6) {
                        const int n = snprintf(cdCell, sizeof cdCell, "%4.2f",
                                               hf.pubCdA[part] / hf.pubVis[part]);
                        /* == 4, not < 6: the row's column claim. If this trips,
                           the fixed cells broke, not the number. */
                        assert(n > 0 && n == 4);
                    } else {
                        memcpy(cdCell, "   -", 5);
                    }
                    /* #1105's two cells, cdCell's discipline: formatted into their own
                       buffers so the assert tests the COLUMN -- a value that outgrows its
                       cell shifts the columns right while snprintf still succeeds.
                       `hides` is a 0..100 fraction; `side` cannot exceed the ship's own. */
                    char hideCell[kFormHideCellChars + 1];
                    const int nh = snprintf(hideCell, sizeof hideCell, "%*.*f",
                                            kFormHideCellChars, 1,
                                            100.0 * hf.pubSideRefused[part]);
                    assert(nh > 0 && nh == kFormHideCellChars);
                    char sideCell[kFormSideCellChars + 1];
                    const int ns = snprintf(sideCell, sizeof sideCell, "%*.*f",
                                            kFormSideCellChars, 2,
                                            hf.pubSideCdA[part]);
                    assert(ns > 0 && ns == kFormSideCellChars);
                    const int n = snprintf(live.formRow, sizeof live.formRow,
                                           "Form: %*.*f m2 visible  cd %s  "
                                           "hides %s%%  side %s m2",
                                           kFormVisCellChars, 2, hf.pubVis[part],
                                           cdCell, hideCell, sideCell);
                    assert(n > 0 && n < (int)sizeof live.formRow);
                    /* "Hull AoA", not "AoA": the airframe's measured angle -- a tank
                       card must not claim a part-local incidence, and there is none to
                       print (#732). q/Mach come from the bill's own flow, so the three
                       rows multiply back: power == drag_cd x q x |vp| x cd x vis. */
                    const int n2 = partFlowRow(live.formFlowRow,
                                               sizeof live.formFlowRow,
                                               "Hull AoA", true,
                                               glm::degrees(hf.pubAlpha),
                                               true, hf.pubQ, hf.pubMach);
                    assert(n2 > 0 && n2 < (int)sizeof live.formFlowRow);
                    const int n3 = partPowerRow(live.formWattsRow,
                                                sizeof live.formWattsRow,
                                                true, hf.pubWatts[part],
                                                hp->formDragWattsPeak);
                    assert(n3 > 0 && n3 < (int)sizeof live.formWattsRow);
                    uiText("%s", live.formRow);
                    uiText("%s", live.formFlowRow);
                    uiText("%s", live.formWattsRow);
                } else {
                    /* Gate closed: the hull's window is dead air -- start it
                       fresh when the flow returns, and let the peak columns
                       keep their numbers exactly as the card's live peak does. */
                    ship->hflow.worstW = 0.0;
                    ship->hflow.nextRead = 0.0;
                    /* Every field dashes, none disappears, and the dashed row count
                       matches the live one (#1098 family): cells from the same
                       static_asserted constants. The peak keeps its number. */
                    const int n = snprintf(live.formRow, sizeof live.formRow,
                                           "Form: %*s m2 visible  cd %4s  "
                                           "hides %*s%%  side %*s m2",
                                           kFormVisCellChars, kFormVisDash, "-",
                                           kFormHideCellChars, kFormHideDash,
                                           kFormSideCellChars, kFormSideDash);
                    assert(n > 0 && n < (int)sizeof live.formRow);
                    const int n2 = partFlowRow(live.formFlowRow,
                                               sizeof live.formFlowRow,
                                               "Hull AoA", false, 0.0, false,
                                               0.0, 0.0);
                    assert(n2 > 0 && n2 < (int)sizeof live.formFlowRow);
                    const int n3 = partPowerRow(live.formWattsRow,
                                                sizeof live.formWattsRow,
                                                false, 0.0, hp->formDragWattsPeak);
                    assert(n3 > 0 && n3 < (int)sizeof live.formWattsRow);
                    uiText("%s", live.formRow);
                    uiText("%s", live.formFlowRow);
                    uiText("%s", live.formWattsRow);
                }
            }
            // --- docking port ------------------------------------------------
            // Docking is intent-driven (Game::updateDocking): the active ship docks only with
            // BOTH an armed port of its own AND a targeted port on another ship. The dock
            // consumes both, so undocking cannot immediately re-dock.
            if(def->docking_port) {
                ImGui::Separator();
                Vehicle *act = g.ship;
                if(act != nullptr && !act->isEva()) {
                    if(act != ship) {
                        // On another ship: make it the dock target (the other ship's half of the intent).
                        if(act->dockTargetPort == ship->parts[part]) {
                            ImGui::Text("Docking target of %s", act->displayName().c_str());
                            if(ImGui::SmallButton("Clear docking target")) {
                                act->dockTargetShip = nullptr;
                                act->dockTargetPort = nullptr;
                            }
                        } else if(ImGui::SmallButton("Target for docking")) {
                            act->dockTargetShip = ship;
                            act->dockTargetPort = ship->parts[part];
                            g.toast("Docking target: %s", ship->displayName().c_str());
                        }
                    } else {
                        // On the ACTIVE ship: arm it as the port that does the mating.
                        if(act->dockArmPort == ship->parts[part]) {
                            ImGui::Text("Armed port of %s", act->displayName().c_str());
                            if(ImGui::SmallButton("Disarm port")) {
                                act->dockArmPort = nullptr;
                            }
                        } else if(ImGui::SmallButton("Arm for docking")) {
                            act->dockArmPort = ship->parts[part];
                            g.toast("Armed port %zu", part);
                        }
                    }
                } else {
                    ImGui::Text("(switch to a controllable ship to use this port)");
                }
                /* #1265: a port that is ALREADY a joint. U peels the OUTERMOST seam only;
                   this row names the joint the clicked part forms -- control follows the
                   port: near port stays put, the far one gives the hull that came off. */
                const int seamIdx = ship->seamAt(ship->parts[part]);
                if(seamIdx >= 0) {
                    ImGui::Separator();
                    uiText("Dock seam: '%s' splits off here, and control follows this port",
                           ship->seams[size_t(seamIdx)].name.c_str());
                    if(ImGui::SmallButton("Undock here")) {
                        undockHere = ship->parts[part];
                    }
                }
            }
            // --- crew (this part is a capsule) ---------------------------------
            // A seat gets an EVA button; a walking kerbal in boarding range gets Board.
            if(def->crew_capacity > 0) {
                ImGui::Separator();
                /* A seat is a suit Part parked in the capsule (part.h), not a Kerbal
                   vehicle. The loop iterates `seats` in place -- no per-frame snapshot
                   (#291) -- and re-reads its own slot each iteration; an EVA hands the
                   suit to the kerbal it minted, so it stays alive. */
                Part *firstSuit = nullptr;
                ImGui::Text("Crew: %d / %d", ship->parts[part]->seatCount(),
                            def->crew_capacity);
                /* Iterate the SLOTS, not a compacted list: the button ids below
                   are slot numbers, so a row keeps its id when a middle seat
                   empties. */
                char btn[32];   // slot ids only ("Exp##exp12"); name ids use std::string below
                for(size_t slot = 0; slot < ship->parts[part]->seats.size(); slot++) {
                    Part *suit = ship->parts[part]->seats[slot];
                    if(suit == nullptr) { continue; }
                    if(firstSuit == nullptr) { firstSuit = suit; }
                    ImGui::PushID(suit);
                    /* The row's two-space indent doubles as the shade dot's
                       room, so naming the person's colour moves nothing. */
                    const float dotr = ImGui::GetFontSize() * 0.28f;
                    const ImVec2 at = ImGui::GetCursorScreenPos();
                    shadeDot(ImGui::GetWindowDrawList(),
                             ImVec2(at.x + dotr,
                                    at.y + ImGui::GetTextLineHeight() * 0.5f),
                             dotr, suitComplexion(suit));
                    ImGui::Text("  %s", seatName(suit).c_str());
                    /* The ## id is not decoration: PushID gives imgui ids, but the
                       test engine registers the LABEL -- N seats registered N
                       identical "EVA"s and none was addressable (#326). */
                    snprintf(btn, sizeof(btn), "EVA##eva%zu", slot);
                    if(ImGui::SmallButton(btn)) {
                        g.kerbalEVA(suit);
                    }
                    ImGui::SameLine();
                    // Per-crew experiment: the "pick a kerbal" path (no roles yet).
                    snprintf(btn, sizeof(btn), "Exp##exp%zu", slot);
                    if(ImGui::SmallButton(btn)) {
                        g.runSeatExperiment(suit);
                    }
                    // What this kerbal is carrying (unrecovered); a repeat still banks, just less.
                    if(!suit->experiments.empty()) {
                        ImGui::Indent();
                        for(const Experiment &he : suit->experiments) {
                            const bool repeat =
                                holdsExperiment(g.science.recovered, he);
                            ImGui::TextDisabled("  %s%s%s",
                                                experimentName(he).c_str(),
                                                measured(he).c_str(),
                                                repeat ? "  (repeat)" : "");
                        }
                        ImGui::Unindent();
                    }
                    ImGui::PopID();
                }
                // Capsule-level "Run Experiment": first seat (stable for
                // --sim-press).
                if(firstSuit != nullptr) {
                    if(ImGui::SmallButton("Run Experiment")) {
                        g.runSeatExperiment(firstSuit);
                    }
                }
                // Free kerbals in boarding reach: a Board button each, plus Store when one holds a
                // finding.
                bool anyInRange = false;
                // Reused buffer: this popup redraws every frame. Not reentrant --
                // the buttons below must not redraw this window, or the walk
                // refills the vector being iterated.
                static std::vector<Kerbal *> free_ks;
                freeKerbalsInto(vehicles, free_ks);
                for(Kerbal *k : free_ks) {
                    // Reach decides what is LISTED; canBoard / canMoveExperiment
                    // decide what is OFFERED -- the same gates the actions ask, so
                    // a button cannot offer what an action would refuse.
                    if(!g.kerbalInRange(k, ship->parts[part])) { continue; }
                    anyInRange = true;
                    // dist is for the on-screen readout only (the gate above did the math).
                    const glm::dvec3 capCom =
                        ship->GetPositionRelTo(ship->parts[part], k->frame);
                    const double dist =
                        glm::length(k->get_center_of_mass() - capCom);
                    /* The annotation names ONE reason, so it cannot go stale when
                       canBoard grows a condition. The gate below is the general
                       predicate; this is just the label. */
                    const bool full = ((int)ship->parts[part]->seatCount()
                                       >= def->crew_capacity);
                    const bool boardable = g.canBoard(k, ship, part);
                    ImGui::PushID(k);
                    /* A walker wears the same shade as a seated one: eva.h's
                       profile() owns that identity. Same two-space indent as the
                       seat rows, so the dot costs no layout. */
                    const KerbalProfile *who = k->profile();
                    const float dotr = ImGui::GetFontSize() * 0.28f;
                    const ImVec2 at = ImGui::GetCursorScreenPos();
                    shadeDot(ImGui::GetWindowDrawList(),
                             ImVec2(at.x + dotr,
                                    at.y + ImGui::GetTextLineHeight() * 0.5f),
                             dotr,
                             who != nullptr ? who->complexion()
                                            : kKerbalBaseGreen);
                    ImGui::Text("  %s (%.1f m)%s", k->displayName().c_str(), dist,
                                full ? "  (capsule full)" : "");
                    ImGui::BeginDisabled(!boardable);
                    /* Same reason as the seat rows: the test engine registers the
                       LABEL, so two kerbals in reach drew two indistinguishable
                       "Board"s (#326). The hidden id names the kerbal. */
                    /* std::string rather than a fixed buffer: the roster puts no
                       limit on a name (crew.cpp:64), and a truncated hidden id
                       would put two walkers back under one label. */
                    const std::string board = "Board##board_" + k->displayName();
                    const bool boardClicked = ImGui::SmallButton(board.c_str());
                    ImGui::EndDisabled();
                    if(boardClicked) {
                        g.kerbalBoard(k, ship, part);
                        /* Boarding DELETES the walking vehicle: `k` is dangling
                           from here on and nothing below may read it. The delete
                           also shifts this loop's vector, so stop the frame and
                           let the windows redraw. */
                        worldChanged = true;
                        ImGui::PopID();
                        break;
                    }
                    /* Store is offered whenever this capsule can take findings: a
                       refusal is a greyed button plus the reason, never a hidden
                       button. Inside canReceive the only refusal left is canHold. */
                    if(!k->parts.empty()) {
                        const std::vector<Experiment> &held =
                            k->parts[0]->experiments;
                        if(!held.empty()) {
                            ImGui::Indent();
                            for(const Experiment &he : held) {
                                const bool repeat =
                                    holdsExperiment(g.science.recovered, he);
                                ImGui::TextDisabled("  %s%s%s",
                                                    experimentName(he).c_str(),
                                                    measured(he).c_str(),
                                                    repeat ? "  (repeat)" : "");
                            }
                            ImGui::Unindent();
                            if(ship->parts[part]->canReceive()) {
                                const bool storable
                                    = g.canMoveExperiment(k->parts[0],
                                                          ship->parts[part], k);
                                if(!storable) {
                                    ImGui::TextDisabled("  (this capsule already"
                                                        " holds that finding)");
                                }
                                ImGui::BeginDisabled(!storable);
                                /* Addressable by WHO deposits (#323): two walkers
                                   in reach draw two of these. */
                                const std::string store
                                    = "Store  (into capsule)##store_" + k->displayName();
                                const bool storeClicked
                                    = ImGui::SmallButton(store.c_str());
                                ImGui::EndDisabled();
                                if(storeClicked) {
                                    g.moveExperiment(k->parts[0],
                                                     ship->parts[part], 0);
                                }
                            }
                        }
                    }
                    ImGui::PopID();
                }
                if(!anyInRange) {
                    ImGui::Text("  (no one in reach to board or store)");
                }
                /* #1276: ground services, drawn whether or not the hull is at a pad:
                   the rule lives in Game::refuelAtPad (answers false and toasts
                   which half failed), so the card never re-derives "am I at an
                   airfield". No worldChanged: a fill moves fluid, not parts. */
                ImGui::Separator();
                if(ImGui::SmallButton("Refuel ship##refuel")) {
                    g.refuelAtPad(ship);
                }
            }
            // --- science (this part is a kerbal suit) --------------------------
            // v1 only kerbals run/hold experiments. The capsule's buttons cover an ABOARD
            // kerbal; this is the free-EVA path.
            if(ship->isEva() && part == 0) {
                Part *suit = ship->parts[part];
                ImGui::Separator();
                if(ImGui::SmallButton("Run Experiment")) {
                    g.runExperiment(static_cast<Kerbal *>(ship));
                }
                ImGui::Text("Experiments: %d", (int)suit->experiments.size());
                for(const Experiment &e : suit->experiments) {
                    ImGui::Text("  %s%s", experimentName(e).c_str(),
                                measured(e).c_str());
                }
            }
            // --- science instrument (this part runs + holds an experiment) ------
            if(!def->experiment_family.empty()) {
                Part *pod = ship->parts[part];
                ImGui::Separator();
                /* THE GAUGE (#665, #667): what this part reads WHERE IT IS BOLTED,
                   run or not. airReadingAt is the same read a run records, so the
                   screen and the finding cannot disagree. Which air it reads is the
                   family's business (experiments.json "measures"); K first, C gloss. */
                const ExperimentDef *fam = defFor(def->experiment_family);
                Vehicle::AirReading read;
                if(fam != nullptr && !fam->measures.empty()
                   && ship->airReadingAt(pod, read)) {
                    // uiText, not ImGui::Text: this row IS the part's observable, so
                    // a case asserts what the player reads rather than a log's echo.
                    if(fam->measures == "pressure") {
                        uiText("Air pressure: %.1f kPa", read.press / 1000.0);
                    } else if(read.temp > 0.0) {
                        uiText("Air temp: %.1f K (%.1f C)", read.temp,
                               celsiusOf(read.temp));
                    } else {
                        /* No air, so no temperature: the dash is --drag-log's own
                           spelling. Printing drag.h's 0 K as a measurement would
                           claim the coldest number in the game. (A barometer reading
                           0 kPa in vacuum is a real value.) */
                        uiText("Air temp: -");
                    }
                }
                /* The pod records a NAME, not a pointer. firstVehicleSeat, not
                   vehicleSeats: this redraws every frame, and the whole list was
                   allocated to name one runner (#291). */
                Part *runnerSuit = firstVehicleSeat(ship);
                std::string runner =
                    runnerSuit != nullptr ? seatName(runnerSuit) : "";
                if(!runner.empty()) {
                    // ##id: keep this distinct from the capsule's "Run Experiment".
                    if(ImGui::SmallButton("Run Experiment##pod_run")) {
                        g.runPodExperiment(pod, runner);
                    }
                } else {
                    ImGui::TextDisabled("Run Experiment  (needs a crew aboard)");
                }
                ImGui::Text("Experiments: %d", (int)pod->experiments.size());
                for(const Experiment &e : pod->experiments) {
                    const bool repeat = holdsExperiment(g.science.recovered, e);
                    // The recorded reading sits beside the name it came with.
                    ImGui::Text("  %s%s%s", experimentName(e).c_str(),
                                measured(e).c_str(), repeat ? "  (repeat)" : "");
                }
                // Take: a WALKING kerbal in reach moves the pod's finding onto their suit (the
                // courier), to then store into a capsule. A seated one can't reach out.
                if(!pod->experiments.empty()) {
                    bool anyTake = false;
                    // Reused buffer + stack label (see the Board loop above).
                    static std::vector<Kerbal *> take_ks;
                    freeKerbalsInto(vehicles, take_ks);
                    for(Kerbal *k : take_ks) {
                        // A successful take empties the pod; the next iteration's
                        // canHold(pod->experiments[0]) would read an empty vector.
                        if(pod->experiments.empty()) { break; }
                        // Guarded here, not inside the gate: canMoveExperiment
                        // cannot protect a caller that already indexed.
                        if(k->parts.empty()
                           || !g.canMoveExperiment(pod, k->parts[0], k)) {
                            continue;
                        }
                        anyTake = true;
                        ImGui::PushID(k);
                        char takeLabel[192];
                        snprintf(takeLabel, sizeof(takeLabel),
                                 "Take  (to %s)##pod_take", k->displayName().c_str());
                        if(ImGui::SmallButton(takeLabel)) {
                            g.moveExperiment(pod, k->parts[0], 0);
                        }
                        ImGui::PopID();
                    }
                    if(!anyTake) {
                        ImGui::TextDisabled("Take  (needs staff on EVA, in reach)");
                    }
                }
            }
            // --- inventory (this part is a container) --------------------------
            // Contained items get Drop (they leave into a free 1-part ship, Game::dropItem);
            // free item ships in pickup range get Pick up.
            if(def->inventory_capacity > 0) {
                Part *cont = ship->parts[part];
                ImGui::Separator();
                ImGui::Text("Inventory: %d / %d",
                            (int)cont->contents.size(),
                            def->inventory_capacity);
                if(cont->contents.empty()) {
                    ImGui::Text("  (empty)");
                }
                /* Snapshot: dropItem erases from contents mid-loop, and
                   a vector erase invalidates the range-for's iterator. The
                   buffer is reused -- this popup redraws every frame. */
                static std::vector<Part *> items;
                items = cont->contents;
                for(size_t ii = 0; ii < items.size(); ii++) {
                    Part *item = items[ii];
                    const char *in = item->def->label().c_str();
                    ImGui::PushID(item);
                    ImGui::Text("  %s  (%.1f kg)", in,
                                item->effectiveMass());
                    /* The hidden id is the row number, same reason as the seat rows
                       (#326): the test engine registers LABELs. It is a SNAPSHOT
                       index -- rows drawn before a drop keep their numbers until
                       the next frame. */
                    char drop_id[32];
                    snprintf(drop_id, sizeof(drop_id), "Drop##drop_%zu", ii);
                    if(ImGui::SmallButton(drop_id)) {
                        g.dropItem(item);
                    }
                    ImGui::PopID();
                }
                // Free item ships in range: a Pick up button each (a crewed ship is not stowable).
                bool anyInRange = false;
                /* Walked by index because a successful "Pick up" deletes a vehicle
                   from the live list: the loop stops there rather than continuing
                   over a shifted index (`worldChanged` redraws next frame). */
                bool stowed = false;
                for(size_t ni = 0; ni < vehicles.size() && !stowed; ni++) {
                    Vehicle *v = vehicles[ni];
                    if(v->isEva()) { continue; }
                    if(v->parts.size() != 1) { continue; }
                    if(v->parts[0]->container != nullptr) { continue; }
                    // A crewed ship is not stowable: its capsule holds a seat.
                    if(firstVehicleSeat(v) != nullptr) { continue; }
                    if(v == ship) { continue; }
                    /* distanceTo: COM-to-COM in the common root frame -- a raw coordinate difference
                       would mix the two frames. */
                    const double dist = ship->distanceTo(v);
                    if(dist > 10.0) { continue; }
                    anyInRange = true;
                    ImGui::PushID(v);
                    ImGui::Text("  %s (%.1f m, %.1f kg)", v->name.c_str(),
                                dist, v->getMass());
                    /* Named by the cargo ship, same reason as "Drop": two free
                       items drew two indistinguishable "Pick up"s. Names are
                       deduped on spawn; std::string avoids truncating onto another. */
                    const std::string pick = "Pick up##pick_" + v->name;
                    if(ImGui::SmallButton(pick.c_str())) {
                        // Picking up the ship you are flying leaves orbit-view -- hand the player back to
                        // the carrier.
                        const bool wasFlying = (g.ship == v);
                        if(g.pickUpItem(v, cont)) {
                            if(wasFlying) { g.select_vehicle(cont->owner); }
                            worldChanged = true;
                            stowed = true;
                        }
                    }
                    ImGui::PopID();
                }
                if(!anyInRange) {
                    ImGui::Text("  (no cargo in range)");
                }
            }
        }
        /* The port card's undock, deferred on purpose: the cut moves parts OUT of this
           hull's list, so the sections above would index a shrunken list. undockAt
           drops this hull's part windows, so the window is gone next frame either way. */
        if(undockHere != nullptr) {
            g.undockAt(undockHere);
            worldChanged = true;
        }
        ImGui::End();
        if(!open) {
            /* Erase by identity, not by idx: a successful pickup may have removed an earlier
               entry and shifted this one off idx. */
            for(auto it = g.part_sels.begin(); it != g.part_sels.end(); ++it) {
                if(it->ship == ship && it->part == part) {
                    g.part_sels.erase(it);
                    break;
                }
            }
        }
        if(worldChanged) { break; }
    }
}

/* The focus frame's +X, passed to OrbitMap::setPlane as the screen-x reference: all
   three combo slots pin to it so switching the plane TILTS rather than rotates
   (#173, #185). */
static const glm::dvec3 kFocusEast(1.0, 0.0, 0.0);

/* The orbit map's plane for one combo slot: a normal in the focus's inertial frame
   plus the screen-x reference (zero length = OrbitMap derives the basis). Both maps
   and --map-dump go through here, and the normals come from uiRefPlane -- so the
   slots, the picture and the numbers cannot drift apart (#173). */
static void mapPlaneBasis(Frame *focusFrame, const glm::dvec3 &orbit_pos,
                          const glm::dvec3 &orbit_vel, bool have_ship, int mode,
                          const glm::dvec3 &target_hat,
                          glm::dvec3 &plane_n, glm::dvec3 &plane_x) {
    const glm::dvec3 h = glm::cross(orbit_pos, orbit_vel);
    const double hl = glm::length(h);
    if(mode == kRefOrbit && !have_ship) {
        // No conic to take a plane from: the rail plane, basis left to OrbitMap.
        plane_n = glm::dvec3(0.0, 1.0, 0.0);
        plane_x = glm::dvec3(0.0, 0.0, 0.0);
        return;
    }
    /* A radial state's h is arithmetic noise, and a zero normal would send
       OrbitMap::setPlane off its canonical branch: read the rail plane there. */
    plane_n = uiRefPlane(focusFrame,
                         hl > 1e-9 ? h / hl : glm::dvec3(0.0, 1.0, 0.0),
                         target_hat, mode).n_hat;
    /* Screen-x pinned to the focus frame's +X in every slot (#185): unpinned, a
       focus far off the system plane pushed setPlane off its canonical branch
       and screen-east disagreed. A SCREEN choice, not the readout's zero
       longitude -- LAN measures from equator_orient * +X (uiRefPlane). */
    plane_x = kFocusEast;
}

/* AN/DN markers: rings, not dots -- the apside markers are dots on the same
   curve and must not read as one glyph. Hues in constants.h: the 3D plane
   overlay marks the same two points. */
static const ImVec4 kColNodeAn(kNodeAnRgb[0], kNodeAnRgb[1], kNodeAnRgb[2], 1.0f);
static const ImVec4 kColNodeDn(kNodeDnRgb[0], kNodeDnRgb[1], kNodeDnRgb[2], 1.0f);

static void drawMapNodes(OrbitMap &map, ImDrawList *dl, const OrbitElements &o,
                         double mu) {
    /* map.n, not the caller's plane_n: setPlane normalized it, and the helper's
       sin(inc) floor only means what the HUD's gate means for a unit normal. */
    glm::dvec3 an(0.0), dn(0.0);
    const int got = orbitNodePoints(o, map.n, mu, an, dn);
    if(got & kNodeAn) {
        dl->AddCircle(map.px(an), 4.5f, ImGui::GetColorU32(kColNodeAn), 0, 1.5f);
    }
    if(got & kNodeDn) {
        dl->AddCircle(map.px(dn), 4.5f, ImGui::GetColorU32(kColNodeDn), 0, 1.5f);
    }
}

/* Fit radius: the orbit's farthest reach -- apoapsis, or the current radius on an
   open conic -- floored at the body's radius. No-op unless the focus changed;
   an orbit that changes under a maneuver does not move the camera. */
static void fitMapView(MapState &m, TerrainBody &body, const ShipView *view,
                       bool force = false) {
    Vehicle *ship = view ? view->ship : nullptr;
    /* The elements must describe an orbit around the body being framed. NOT
       caught: a conic sampled before its own SOI re-home passes -- safe by
       phase (re-homes run in the update pass), not by this check (#810). */
    assert(!ship || ship->m_parent == &body);
    if(!force) {
        if(m.fit_body == &body && m.fit_ship == ship) { return; }
        if(m.posed) {
            m.fit_body = &body;
            m.fit_ship = ship;
            return;
        }
    }
    assert(body.radius > 0.0f);
    double extent = body.radius;
    if(view) {
        const OrbitElements &o = view->o;
        // An open conic has no apoapsis; its reach is the current radius, and
        // the open arc is truncated at the view edge.
        const double reach = o.traj == TrajectoryClass::Elliptic ? o.apoapsis_r
                                                                : o.distance;
        if(reach > extent) { extent = reach; }
    }
    m.scale = std::clamp((float)(extent / kMapFitRadiusPx), kMapMinScale, kMapMaxScale);
    m.pan = ImVec2(0.0f, 0.0f);
    m.fit_body = &body;
    m.fit_ship = ship;
    m.posed = false;
    printf("[mapfit] %s: body %.0f m, fit %.0f m -> %.1f m/px\n",
           body.name.c_str(), body.radius, extent, m.scale);
    fflush(stdout);
}

// The orbital map: right-clicking cycles its chrome (full window -> bare map -> no
// window).
void drawUIMap(Game &g) {
    // flightDrawUi draws the map AFTER the windows, and the Ship List is one: a switch
    // there leaves the conic describing the previous vessel.
    syncShipView(g);
    TransferPlanner &planner = g.xferPlanner;
    Vehicle *ship = g.ship;
    std::vector<Vehicle *> &vehicles = g.vehicles;
    OrbitElements &o = g.hud.view.o;
    double &mu = g.hud.view.mu;
    glm::dvec3 &orbit_pos = g.hud.view.orbit_pos;
    glm::dvec3 &orbit_vel = g.hud.view.orbit_vel;
    float &map_scale = g.map.scale;
    int &map_plane = g.map.plane;
    ImVec2 &map_pan = g.map.pan;
    int &map_mode = g.map.mode;
    auto xferTarget = [&] { return planner.target(); };   // resolved per read (#392)
    auto &xfer = planner.xfer;

    // Mode 2 strips the chrome: the window is invisible but still hit-tested, so the map
    // keeps pan/zoom and the right-click cycle. The table's options are const, hence a
    // per-frame copy.
    ui::Options mapOpts = kWins[W_OrbitalMap].opts;
    if(map_mode == 2) {
        mapOpts.flags |= ImGuiWindowFlags_NoDecoration |
                         ImGuiWindowFlags_NoBackground;
    }
    drawWin(g, W_OrbitalMap, mapOpts, [&] {
        // Right-click cycles the chrome. Over the map this is safe: imgui owns the mouse,
        // so the RMB camera orbit (gated on !WantCaptureMouse) never fires.
        if(ImGui::IsWindowHovered() &&
           ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
            map_mode = (map_mode + 1) % 3;
        }
        /* Fitted before the trajectory sampling reads map_scale for its extent.
           No ship (retired mid-frame, or a new game before first launch): frame
           home, as the Tracking copy already does (#810). */
        TerrainBody *focus = ship ? ship->m_parent : g.home;
        fitMapView(g.map, *focus, &g.hud.view);
        const float avail_w = ImGui::GetContentRegionAvail().x;
        const float avail_h = ImGui::GetContentRegionAvail().y;
        const float isp = ImGui::GetStyle().ItemSpacing.y;
        const float legend_h = std::max(16.0f, ImGui::GetTextLineHeight());
        // Controls above the map so they stay visible when the window is short.
        // Legend rows clipped to what the window can carry: a narrow one can want
        // more rows than it is tall, and map_h at 0 would leave ##mapnav dead.
        const float row_h = legend_h + isp;
        const float widget_h = ImGui::GetFrameHeight() + isp;
        int leg_rows = 1;
        int want_rows = 1;
        if(map_mode == 0) {
            const int room = std::max(1, (int)((avail_h - widget_h) / row_h));
            want_rows = legendRowsFor(avail_w);
            leg_rows = std::min(want_rows, room);
        }
        const float controls_h = (map_mode == 0)
            ? row_h * leg_rows + widget_h
            : 0.0f;
        const float map_w = std::max(0.0f, avail_w);
        const float map_h = std::max(0.0f, avail_h - controls_h);
        // The ship's trajectory: a closed Kepler ellipse, or an open arc when the
        // conic is escaping.
        const bool closed = (o.traj == TrajectoryClass::Elliptic);
        // A reference into the per-ship cache (closed hits; open reuses the
        // buffer) -- never a copy every frame.
        const std::vector<glm::dvec3> *traj_pts = nullptr;
        if(closed) {
            // Per-ship cache, trusted only while the ship is ON RAILS; off rails the orbit is
            // moving, so re-sample every frame. Fixed N (not the body-orbit LOD count): the
            // Surface Map shares this entry.
            const int N = 64;
            traj_pts = &orbit_caches[(const void *)ship].sample(
                orbit_pos, orbit_vel, mu, N, ship->onRails);
        } else {
            // Open trajectory: an arc around periapsis, truncated where it would run to infinity.
            // r_cap is the view extent, never below a few periapsis radii or the current radius.
            const double r_cap = std::max<double>(
                std::max(map_w, map_h) * (double)map_scale,
                std::max(4.0 * o.periapsis_r, o.distance));
            const int N = 64;
            traj_pts = &orbit_caches[(const void *)ship].sampleOpen(
                orbit_pos, orbit_vel, mu, N, r_cap);
        }

        // Periapsis (both cases) and apoapsis (closed only): a closed orbit propagates to
        // each exactly.
        glm::dvec3 peri_p, apo_p, tmp;
        bool have_peri = false, have_apo = false;
        if(closed) {
            if(o.time_to_peri > 0.0) {
                propagateKepler(orbit_pos, orbit_vel, mu, o.time_to_peri, peri_p, tmp);
                have_peri = true;
            }
            if(o.time_to_apo > 0.0) {
                propagateKepler(orbit_pos, orbit_vel, mu, o.time_to_apo, apo_p, tmp);
                have_apo = true;
            }
        } else {
            const glm::dvec3 h = glm::cross(orbit_pos, orbit_vel);
            const double hl = glm::length(h);
            if(hl > 1e-9) {
                const glm::dvec3 evec =
                    glm::cross(orbit_vel, h)/mu - orbit_pos/o.distance;
                const double el = glm::length(evec);
                if(el > 1e-9) {
                    peri_p = (o.periapsis_r / el) * evec;
                    have_peri = true;
                }
            }
        }

        // The map plane -- a normal in the focus's inertial frame; OrbitMap derives an
        // in-plane basis from it.
        glm::dvec3 plane_n, plane_x;
        mapPlaneBasis(focus->frame, orbit_pos, orbit_vel, true, map_plane,
                      g.hud.view.target_h_hat, plane_n, plane_x);

        // KSP-inspired palette: your orbit green, the transfer blue, other bodies gray; the
        // focus, ship dot and labels use ink contrasting the window background.
        const ImVec4 bg = ImGui::GetStyle().Colors[ImGuiCol_WindowBg];
        const ImU32 ink       = contrastingColor(bg);
        const ImU32 col_ship  = ImGui::GetColorU32(ImVec4(0.20f, 0.80f, 0.40f, 1.0f));
        const ImU32 col_apsis = col_ship;  // periapsis / apoapsis: part of your orbit
        const ImU32 col_xfer  = ImGui::GetColorU32(ImVec4(0.35f, 0.55f, 1.00f, 1.0f));
        const ImU32 col_vessel = ImGui::GetColorU32(ImVec4(1.00f, 0.62f, 0.22f, 1.0f));
        const ImU32 col_child = ImGui::GetColorU32(ImVec4(0.55f, 0.55f, 0.55f, 1.0f));
        // Asteroid and comet rails: one offset off whichever canvas this window
        // draws on (see drawSystemBodyOrbits).
        const ImU32 col_minor = ImGui::GetColorU32(quietRgba(bg, kMinorQuiet));
        const ImU32 col_body  = ink;
        const ImU32 col_sel   = ImGui::GetColorU32(ImVec4(0.90f, 0.90f, 0.90f, 1.0f));
        const ImU32 soi_col   = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.30f));
        // The near-body shell ring (science + surface-frame boundary), gray like the SOI.
        const ImU32 shell_col = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.35f));
        // Atmosphere top: a desaturated-blue disk behind the body, so the rim marks where
        // the air ends.
        const ImU32 col_atmo = ImGui::GetColorU32(ImVec4(0.35f, 0.50f, 0.66f, 0.20f));
        ImDrawList *dl = ImGui::GetWindowDrawList();

        // Controls (mode 0 only), pinned ABOVE the map so they stay on a short window.
        if(map_mode == 0) {
            auto legend = [&](const char *label, ImU32 col, LegSwatch kind) {
                const ImVec2 p = ImGui::GetCursorScreenPos();
                const float half = kLegSwatchPx * 0.5f;
                // Centred on the row imgui will give this item, not on a literal: at
                // --font-size 26 and up a fixed 8 px centre rides above the word.
                const ImVec2 c(p.x + half, p.y + legend_h * 0.5f);
                // Each glyph is the shape the map draws for this kind, at the size
                // the legend can afford: a generic chip would name none of them.
                if(kind == kLegDot) {
                    dl->AddCircleFilled(c, half, col);
                } else if(kind == kLegRing) {
                    dl->AddCircle(c, half, col, 0, 1.5f);
                } else if(kind == kLegRingDot) {
                    dl->AddCircleFilled(c, half * 0.6f, ink);
                    dl->AddCircle(c, half, col, 0, 1.5f);
                } else {
                    dl->AddLine(ImVec2(p.x, c.y), ImVec2(p.x + kLegSwatchPx, c.y), col, 1.5f);
                }
                ImGui::Dummy(ImVec2(kLegSwatchPx, legend_h));
                // The label belongs to its swatch, so it gets imgui's label gap rather
                // than the between-items gap (what a Checkbox uses).
                ImGui::SameLine(0.0f, ImGui::GetStyle().ItemInnerSpacing.x);
                // uiText, not TextUnformatted: the row is then in the --ui-list registry,
                // so "the legend is one line" is a fact a case can read off the rects
                // instead of one I re-measure by hand (#885).
                uiText("%s", label);
            };
            // kMapLegend order, palette first.
            const ImU32 leg_col[kMapLegendN] = {
                col_ship, col_vessel, ImGui::GetColorU32(kStationRgba),
                col_xfer, col_child, col_apsis,
                ImGui::GetColorU32(kColNodeAn), ImGui::GetColorU32(kColNodeDn)
            };
            // avail_w is GetContentRegionAvail() taken at this same cursor, so measure
            // the row from here -- the cursor starts at WindowPadding, not 0, and an
            // un-normalised test wraps one item early.
            const float row_x0 = ImGui::GetCursorPosX();
            int drawn_rows = 1;
            for(size_t i = 0; i < kMapLegendN; i++) {
                // The live cursor, not an accumulator: imgui's own spacing is the truth.
                // The cursor already carries the SameLine gap that precedes this item, so
                // legendItemW adds only the item -- the same two terms legendRowsFor uses.
                if(i && ImGui::GetCursorPosX() - row_x0
                          + legendItemW(kMapLegend[i].label) > avail_w) {
                    ImGui::NewLine();
                    ++drawn_rows;
                }
                legend(kMapLegend[i].label, leg_col[i], kMapLegend[i].kind);
                if(i + 1 < kMapLegendN) { ImGui::SameLine(); }
            }
            /* Two walks of one greedy fit: legendRowsFor reserves the rows, the live
               cursor draws them. If they part company the controls slide over the
               map (#885 at a bigger font), so pin it rather than trust the comment. */
            assert(drawn_rows == want_rows);
            // Map plane (half-width) + reset view.
            /* The fourth slot orients the map into the TARGET window's target orbit.
               It needs a target, so picking one without is refused rather than
               silently re-orienting. The widget shows the plane the map is ACTUALLY
               in (RefPlane::mode), not the saved choice: a target that vanishes
               falls back to the ecliptic. The choice itself survives. */
            static const char *kPlanes[] = { "Equatorial", "Ecliptic", "Orbital",
                                             "Target orbit" };
            ImGui::PushItemWidth(avail_w * 0.5f);
            int plane_sel = g.hud.view.ref_plane.mode;
            if(uiCombo("Map plane", &plane_sel, kPlanes, 4)) {
                if(plane_sel == kRefTarget && !g.hud.view.target_plane_ok) {
                    g.toast("No transfer target: pick one in the TARGET window");
                } else {
                    map_plane = plane_sel;
                }
            }
            ImGui::PopItemWidth();
            ImGui::SameLine();
            if(ImGui::Button("Reset view")) {
                fitMapView(g.map, *focus, &g.hud.view, true);
            }
        }

        // The focus (parent body) sits at the map's centre plus the pan offset.
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const float center_x = p0.x + map_w * 0.5f;
        const float center_y = p0.y + map_h * 0.5f;

        // An invisible button sized to the map: it captures the mouse, so a left-drag pans
        // the map instead of moving the window.
        ImGui::InvisibleButton("##mapnav", ImVec2(map_w, map_h));
        const bool over_map = ImGui::IsItemHovered();
        const ImGuiIO &g_io = ImGui::GetIO();
        if(over_map && g_io.MouseWheel != 0.0f) {
            // Wheel zooms to the cursor (the world point under the mouse stays put).
            const float factor = (g_io.MouseWheel > 0.0f) ? 0.8f : 1.25f;
            const float old_scale = map_scale;
            float new_scale = old_scale * factor;
            if(new_scale < kMapMinScale) { new_scale = kMapMinScale; }
            if(new_scale > kMapMaxScale) { new_scale = kMapMaxScale; }
            const ImVec2 mouse = ImGui::GetMousePos();
            const float u = mouse.x - (center_x + map_pan.x);
            const float v = mouse.y - (center_y + map_pan.y);
            map_pan.x = (mouse.x - u * old_scale / new_scale) - center_x;
            map_pan.y = (mouse.y - v * old_scale / new_scale) - center_y;
            map_scale = new_scale;
            g.map.posed = true;
        }
        if(ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            map_pan.x += g_io.MouseDelta.x;
            map_pan.y += g_io.MouseDelta.y;
            g.map.posed = true;
        }

        OrbitMap proj;
        proj.cx = center_x + map_pan.x;
        proj.cy = center_y + map_pan.y;
        proj.scale = map_scale;
        proj.setPlane(plane_n, plane_x);
        const ImVec2 focus_px = proj.px(glm::dvec3(0.0, 0.0, 0.0));

        // The body selected in the TARGET window, highlighted on the map; nullptr for a
        // ship target.
        TerrainBody *sel_body = nullptr;
        if(const auto *t = xferTarget()) { sel_body = t->body; }

        // SOI ring, faint. Skipped when sub-pixel or far off-view (a huge circle is useless
        // and expensive).
        auto draw_soi = [&](const glm::dvec3 &center, double soi_m, ImU32 col) {
            if(soi_m <= 0.0) { return; }
            const float r_px = (float)(soi_m / map_scale);
            if(r_px < 1.0f || r_px > 4000.0f) { return; }
            proj.drawRing(dl, center, soi_m, col, 1.0f);
        };

        /* Everything the map draws is clipped to the map rect: the legend and plane
           combo sit above it, and unclipped rails (a 400 AU comet needle reaches
           everywhere) painted straight over them. */
        // Reused across frames (flush() empties it); cleared here too so a partial
        // frame can never leave a name for the next one.
        static thread_local MapLabelPass labels;
        labels.reset();
        const MapViewRect view{p0.x, p0.y, p0.x + map_w, p0.y + map_h};
        dl->PushClipRect(p0, ImVec2(p0.x + map_w, p0.y + map_h), true);
        // Drawn before the ship's orbit so the ship sits on top.
        drawSystemBodyOrbits(g, focus, proj, dl, view, map_scale,
                             sel_body, col_child, col_minor, col_sel, ink,
                             soi_col, labels);
        // The focus body's own SOI -- the gravitational regime the ship is inside.
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->frame->soi, soi_col);
        // The near-body (rotating-frame) shell -- drives the science orbit cut and the
        // surface-frame flip.
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->rot_frame->soi, shell_col);

        // top() is metres above MEAN SEA, so the disk starts at the datum (#406).
        const double atmo_top = focus->surface.atmosphere.top();
        if(atmo_top > 0.0) {
            proj.drawBody(dl, glm::dvec3(0.0, 0.0, 0.0),
                         focus->seaLevelRadius() + atmo_top, col_atmo, 3.0f);
        }
        // closed=true for the ellipse; false for the open arc (a chord would close it).
        proj.drawOrbit(dl, *traj_pts, col_ship, 1.0f, closed);
        const float focus_r_px = proj.bodyRadiusPx(focus->radius, 3.0f);
        labels.disc(focus_px, focus_r_px, col_body);
        // Tier 0: the focus is drawn in ink, so a name across it is ink on ink.
        labels.block(focus_px, focus_r_px, 0);
        /* Lines end here: every body disc lands as one solid layer, so the markers
           and names drawn after it stay legible. */
        labels.flushDiscs(dl);
        const ImVec2 ship_px = proj.px(orbit_pos);
        dl->AddLine(focus_px, ship_px, ink, 1.0f);
        dl->AddCircleFilled(ship_px, 5.0f, ink);
        dl->AddCircle(ship_px, 8.0f, col_ship, 0, 1.5f);
        // The ship's name is the one name it keeps: the orbiting body sits under it
        // at any planning zoom.
        labels.block(ship_px, 9.0f, kLabelShip);
        // Prograde (velocity) arrow.
        proj.drawArrow(dl, orbit_pos, orbit_vel, 24.0f, col_ship, 1.5f);
        // Apside markers only mean anything for a non-circular orbit.
        if(o.ecc > 1e-3) {
            if(have_peri) { proj.drawDot(dl, peri_p, 4.0f, col_apsis); }
            if(have_apo)  { proj.drawDot(dl, apo_p,  4.0f, col_apsis); }
        }
        // AN/DN against the plane this map is showing.
        drawMapNodes(proj, dl, o, mu);

        // Every other ship in this body: its orbit (when closed) plus a dot + label. An escaping
        // ship has no closed orbit -- sample() returns empty -- so only its marker shows.
        {
            Frame *inertial = ship->frame->getNonRotFrame();
            for(auto *s : vehicles) {
                if(s == ship || !s->frame || s->frame->body != focus) {
                    continue;
                }
                Frame *tsf = s->frame;
                const glm::dvec3 tcom = s->get_center_of_mass();
                const glm::dmat3 O = tsf->GetOrientRelTo(inertial);
                const glm::dvec3 r2 = O * tcom + tsf->GetPositionRelTo(inertial);
                const glm::dvec3 v2 = O * (s->GetVel()
                                          + tsf->GetStasisVelocity(tcom))
                                    + tsf->GetVelocityRelTo(inertial);
                const int N = 64;
                const std::vector<glm::dvec3> &tpts =
                    orbit_caches[(const void *)s].sample(
                        r2, v2, mu, N, s->onRails);
                if(!tpts.empty()) {
                    proj.drawOrbit(dl, tpts, col_vessel, 1.0f);
                }
                const ImVec2 tpx = proj.px(r2);
                dl->AddCircleFilled(tpx, 3.0f, col_vessel);
                labels.add(tpx, 3.0f, col_vessel, s->displayName().c_str(), kLabelShip);
            }
        }

        /* Stations around this body: an orbital platform's conic plus a marker, an air
           platform a marker only (#872). After the discs, with the other markers. */
        drawMapStations(g, focus, proj, dl, view, map_scale, labels);

        /* Paired on IDENTITY, not index: xfer.target is the identity the solve was
           computed for, so clicking "none" stops the pair matching in the same frame
           (index pairing read xferTargets[-1], #392). And xfer.subject: this line
           draws the leg from the CURRENT map position with the solve's departure
           velocity, so a subject mismatch is one hull's place along another's burn
           (#809). select_vehicle drops the solve, so the test never draws the stale
           window-pass case. */
        if(xfer.valid && xfer.target == planner.xfer_sel && xfer.subject == g.ship) {
            const TransferSolution &sol = xfer.sol;
            // Even-in-anomaly (not uniform-in-time) so the leg draws with an even outline.
            std::vector<glm::dvec3> xfer_pts =
                sampleTransferArc(orbit_pos, sol.v_departure, mu, sol.tof, 64);
            proj.drawOrbit(dl, xfer_pts, col_xfer, 1.5f, /*closed=*/false);
            const glm::dvec3 &arrival = xfer_pts.back();
            proj.drawDot(dl, arrival, 4.0f, col_xfer);
            char xfer_label[96];
            snprintf(xfer_label, sizeof(xfer_label), "%s  %.0f m/s",
                     xfer.target.name.c_str(), sol.total_dv);
            const ImVec2 apx = proj.px(arrival);
            labels.add(apx, 4.0f, col_xfer, xfer_label, kLabelXfer);
        }

        // Names last: every line in the window is down by now, so no rail, SOI ring or
        // transfer leg can cross a name.
        labels.flush(dl, view, focus_px);
        dl->PopClipRect();
    });
}

/* --- the flight recorder's window (#972) ---------------------------------
   The player's half of telemetry: the flight just flown, read as a profile.
   Anchors on the map (drawn after drawUIMap): BottomLeft is taken, so the graph
   runs to its right along the bottom. */

/* Each visible channel stretched onto its OWN min..max, which is what lets one graph
   carry channels decades apart in units; nothing on the axis turns 0.7 back into
   kPa (#990 anchors a readout to one sample instead). The ring's samples cannot be
   plotted where they lie, hence a getter rather than a strided PlotLine -- and still
   no second buffer to drift from the trace, recorder.h's whole rule. Ranges from
   recorder.h's recExtent, so the graph and its tests agree. */
struct RecNorm {
    const RecPoint *base;            // this span's first sample
    double RecSample::*get;          // the channel
    double mn;                       // the channel's own minimum, in its own units
    double lo;                       // where mn lands on the 0..1 axis
    double k;                        // 1 / (max - mn); 0 for a flat channel
};

static ImPlotPoint recNormPoint(int i, void *user) {
    const RecNorm &n = *(const RecNorm *)user;
    const double v = n.base[i].s.*(n.get);
    /* A NaN reading stays NaN and leaves both segments touching it undrawn -- the
       gap the trace's "-" claims. SkipNaN would do the opposite. */
    return ImPlotPoint(n.base[i].sim_t, n.lo + (v - n.mn) * n.k);
}

/* One margin, both axes (y is always exactly 1.0 when normalised): without it the
   top and bottom of every line draw half their width off the frame. Also the y
   span the readout's marker line runs across (#990). */
static constexpr double kRecMargin = 0.02;

/* The plot's frame rect, written every frame and read by the NEXT frame's gesture
   test. Frame-local, not HudState: pixel geometry of a window that may be closed. */
static ImVec2 gRecFrameMin = ImVec2(0.0f, 0.0f);
static ImVec2 gRecFrameMax = ImVec2(0.0f, 0.0f);

/* Where a left press went down inside the graph, and how far the pointer has
   strayed from there since, so a release can tell a click (pin the readout) from
   the start of a pan. Frame-local like the rect above. */
static bool gRecPress = false;
static ImVec2 gRecPressPos = ImVec2(0.0f, 0.0f);
static float gRecWander = 0.0f;   // squared px, so no sqrt in the frame loop

/* One fixed colour per channel index (#990): ImPlot picks a line's colour by ITEM
   CREATION ORDER, so toggling a channel off and back on would reappear in a
   different hue. Hues step by the golden ratio so table neighbours never land
   next to each other on the wheel. */
static ImVec4 recChanColor(int i) {
    float r = 0.0f, g = 0.0f, b = 0.0f;
    ImGui::ColorConvertHSVtoRGB(std::fmod(i * 0.618034f, 1.0f), 0.62f, 0.92f, r, g, b);
    return ImVec4(r, g, b, 1.0f);
}

/* The [recwin] pin line: the visible channels only, through the same formatter the
   drawn rows use, so the log and the picture report one number per channel per
   sample -- and a test can EXPECT exactly what a pilot sees. */
static void recPrintPin(const RecRing &ring, int sel, const bool *vis) {
    const RecSample &s = ring.at(sel).s;
    char buf[512];
    int n = snprintf(buf, sizeof buf, "[recwin] pin t=%.2f", ring.at(sel).sim_t);
    /* snprintf reports the length it WANTED, so a truncating call leaves n past the
       buffer. Clamp and stop: a line that runs out mid-flight should still print. */
    if(n < 0 || n >= (int)sizeof buf) { n = (n < 0 ? 0 : (int)sizeof buf - 1); }
    for(int i = 0; i < kRecNumCh && n < (int)sizeof buf - 1; i++) {
        if(!vis[i]) { continue; }
        char val[32];
        recFmtReading(kRecChans[i], s, val, sizeof val);
        const int w = snprintf(buf + n, sizeof buf - n, " %s=%s", kRecChans[i].key, val);
        if(w < 0) { break; }
        n += w;
        if(n >= (int)sizeof buf) { n = (int)sizeof buf - 1; }
    }
    /* key=value with no units, deliberately the trace file's own grammar: a test
       comparing a printed number to a trace row should not strip units. */
    printf("%s\n", buf);
}

void drawUIRecorder(Game &g) {
    drawWin(g, W_Recorder, [&] {
        RecRing &ring = g.rec.ring;
        HudState &hud = g.hud;
        /* The default channel set lives in recorder.h beside the channel names, so
           the table stays the one place that knows what a graph means. Session
           state, not save state (HudState::rec_chan). */
        if(!hud.rec_seeded) {
            for(int i = 0; i < kRecNumCh; i++) { hud.rec_chan[i] = kRecChans[i].dflt; }
            hud.rec_seeded = true;
        }

        /* What the ring holds, computed once for the frame: the runs the plot draws
           and the chapter marks over them. Asked before the controls because the
           Pause print reports the marks too. */
        int idx[2], len[2];
        const int nspans = ring.spans(idx, len);
        double stage_xs[kRecMarkMax], seam_xs[kRecMarkMax];
        const int nstage = recMarks(ring, false, stage_xs, kRecMarkMax);
        const int nseam = recMarks(ring, true, seam_xs, kRecMarkMax);

        if(ImGui::Button("Start")) {
            ring.clear();
            hud.rec_pinned = false;    // a fresh recording has nothing to hold still
            /* Re-arms the run-clock baseline the RING samples carry, not what the
               graph counts (plot x is RecPoint::sim_t): Start empties history
               without restarting the clock. */
            g.rec.ring_armed = false;
            g.rec.paused = false;
            printf("[recwin] start\n");
        }
        ImGui::SameLine();
        /* Greyed until there is something to hold. The recorder starts held
           (Recorder::paused), so the first move in this window is Start; and a
           control that only appears once it is useful is a control that could not
           be found when it was not. */
        ImGui::BeginDisabled(ring.count == 0);
        if(ImGui::Button(g.rec.paused ? "Resume" : "Pause")) {
            g.rec.paused = !g.rec.paused;
            /* n=/span= because "the hold froze the ring" is a claim about how much
               flight the picture keeps; span= in MISSION seconds is the only place
               the plot's x axis gets pinned now that an empty ring opens the window. */
            const double held = ring.count > 1
                              ? ring.at(ring.count - 1).sim_t - ring.at(0).sim_t : 0.0;
            printf("[recwin] paused=%d n=%d span=%.0fs marks=%d+%d\n",
                   g.rec.paused ? 1 : 0, ring.count, held, nstage, nseam);
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if(ImGui::Button("Clear")) {
            ring.clear();
            hud.rec_pinned = false;    // the pinned sample is gone with it
            g.rec.ring_armed = false;
            printf("[recwin] clear\n");
        }
        ImGui::SameLine();
        /* Fit only has meaning because the auto-fit below exists: scrolling or
           dragging the graph gives the view to the pilot, and this takes it back. */
        if(ImGui::Button("Fit")) { hud.rec_fit = true; printf("[recwin] fit=on\n"); }
        ImGui::SameLine();
        /* Greyed unless something is pinned, for the same reason Pause is. It exists
           because the pin cannot be released by clicking the graph again: with the
           view parked, implot's x range moves under the cursor between frames. */
        ImGui::BeginDisabled(!hud.rec_pinned);
        if(ImGui::Button("Unpin")) {
            hud.rec_pinned = false;
            printf("[recwin] unpin\n");
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        /* Whose flight this is: the ring follows the active hull and empties on
           selection change. The clause after it is needed because both axes are
           undecorated to buy plot (#990 puts the numbers back). */
        ImGui::TextDisabled("%s: each line on its own min..max",
                            g.ship ? g.ship->name.c_str() : "(no hull)");

        /* Thirteen toggles are wider than the window, and SameLine draws past the
           right edge without complaining -- so the row is broken by hand against
           the measured width. The label is the channel KEY, so legend, trace column
           and toggle cannot drift; units are nowhere on this window (the y axis is
           each channel's own min..max, and units stopped the 13 labels fitting).
           SameLine can only break a row early -- never overlap two boxes. */
        const float left = ImGui::GetCursorPosX();
        /* The frame's own width, not the content region: the graph spans full width,
           so a content-region row runs off the edge (clipped at 560 px once). */
        const float right = ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x;
        const float ispace = ImGui::GetStyle().ItemSpacing.x;
        const float box = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x;
        float line_end = left;
        int nvis = 0;
        for(int i = 0; i < kRecNumCh; i++) {
            const float w = box + ImGui::CalcTextSize(kRecChans[i].key).x;
            if(i && line_end + ispace + w <= right) {
                ImGui::SameLine();
                line_end += ispace;
            } else {
                line_end = left;
            }
            ImGui::Checkbox(kRecChans[i].key, &hud.rec_chan[i]);
            line_end += w;
            if(hud.rec_chan[i]) { nvis++; }
        }

        if(ring.count < 2) {
            /* Two samples, not one: a single point has no width to fit, and implot
               would lock the x axis onto it. */
            ImGui::TextDisabled(g.rec.paused ? "(not recording - press Start)"
                                             : "(no samples yet)");
        } else if(nvis == 0) {
            ImGui::TextDisabled("(no channels on)");
        } else {
            int nempty = 0;   // visible channels the ring holds no reading for; said under the plot
            /* Frame rect measured BEFORE BeginPlot: after it the cursor sits below
               the reserved area. Saved for the NEXT frame's gesture test, which has
               to run ahead of the axis setup -- any ImPlot query calls SetupLock
               (implot.cpp:2222 asserts a Setup call afterwards). */
            ImVec2 fr0 = ImGui::GetCursorScreenPos();
            ImVec2 frs = ImGui::GetContentRegionAvail();
            gRecFrameMin = fr0;
            gRecFrameMax = ImVec2(fr0.x + frs.x, fr0.y + frs.y);
            if(ImPlot::BeginPlot("##rec", ImVec2(-1.0f, -1.0f), ImPlotFlags_NoMenus)) {
                /* The pilot took the view: scroll or drag, not any press. Asked
                   BEFORE the limits below: pinning them with ImPlotCond_Always in
                   the same frame swallows the gesture (IsInputLocked reads exactly
                   that), so a pinned axis refuses the wheel. Fit hands follow back. */
                const ImGuiIO &io = ImGui::GetIO();
                const bool overGraph = io.MousePos.x >= gRecFrameMin.x &&
                                       io.MousePos.y >= gRecFrameMin.y &&
                                       io.MousePos.x <= gRecFrameMax.x &&
                                       io.MousePos.y <= gRecFrameMax.y;
                if(hud.rec_fit && overGraph &&
                   (io.MouseWheel != 0.0f
                    || ImGui::IsMouseDragging(ImGuiMouseButton_Left)
                    || ImGui::IsMouseDragging(ImGuiMouseButton_Right))) {
                    hud.rec_fit = false;
                    printf("[recwin] fit=off\n");
                }
                /* No axis labels, ticks or grid lines: an axis that reserves no
                   gutter gives the plot the whole frame, and the only vertical
                   lines here should be the chapter marks below. NoMenus: a
                   right-click menu writes axis.Flags directly and SetupAxis only
                   rewrites flags that differ from last frame, so a menu choice
                   would stick for the session. Telemetry keeps its menus. */
                ImPlot::SetupAxis(ImAxis_X1, nullptr, ImPlotAxisFlags_NoDecorations |
                                                         ImPlotAxisFlags_NoMenus);
                /* x spans the flight the ring holds, asked for EVERY frame: implot
                   fits an axis once (CanInitFit), so a live recorder otherwise
                   locks onto whatever the ring held when the window opened. */
                if(hud.rec_fit) {
                    double t0 = 0.0, t1 = 0.0;
                    recTimeExtent(ring, &t0, &t1);
                    const double pad = (t1 - t0) * kRecMargin;
                    ImPlot::SetupAxisLimits(ImAxis_X1, t0 - pad, t1 + pad,
                                            ImPlotCond_Always);
                }
                /* The y limits stay pinned even with the axis hidden: they ARE the
                   normalisation, and a view with no unit cannot be dragged into one. */
                ImPlot::SetupAxis(ImAxis_Y1, nullptr, ImPlotAxisFlags_NoDecorations |
                                                         ImPlotAxisFlags_NoMenus);
                ImPlot::SetupAxisLimits(ImAxis_Y1, -kRecMargin, 1.0 + kRecMargin,
                                        ImPlotCond_Always);
                /* South: an East legend eats the plot's width. NoButtons: the
                   checkboxes above are the toggles -- a second, unreachable way to
                   hide a line is how a legend disagrees with the window. */
                ImPlot::SetupLegend(ImPlotLocation_South, ImPlotLegendFlags_NoButtons);
                /* Which channels got a line this frame: a channel that drew nothing
                   gets a dimmed readout row -- a hue with nothing under it is how a
                   swatch starts an argument with the graph. */
                bool drew[kRecNumCh] = {};
                for(int i = 0; i < kRecNumCh; i++) {
                    if(!hud.rec_chan[i]) { continue; }
                    double mn = 0.0, mx = 0.0;
                    int nread = 0;
                    recExtent(ring, kRecChans[i].get, &mn, &mx, &nread);
                    if(nread == 0) {
                        /* No line to fake: an all-dash channel has no range, so a
                           flat line would claim a reading the file cannot back up.
                           Counted and said under the plot instead. */
                        nempty++;
                        continue;
                    }
                    /* The KEY verbatim: ImPlot hashes the whole label, so a label
                       carrying min..max made a NEW item every frame -- hue change
                       mid-flight, item pool growing forever. Same label on both runs
                       of a wrapped ring gives one colour and ONE legend row, but
                       does not join them geometrically (recorder.h names the gap). */
                    RecNorm norm;
                    norm.get = kRecChans[i].get;
                    norm.mn = mn;
                    const double range = mx - mn;
                    /* A flat channel has no range to divide by; it draws across the
                       middle rather than vanishing at the bottom. */
                    norm.lo = range > 0.0 ? 0.0 : 0.5;
                    norm.k = range > 0.0 ? 1.0 / range : 0.0;
                    ImPlotSpec spec;
                    /* Pinned to the channel's index, not implot's creation order, so
                       toggle, legend, line and readout stay one colour. */
                    spec.LineColor = recChanColor(i);
                    /* NO SkipNaN -- that is the flag which BRIDGES a dash. Without
                       it both segments touching a NaN sample are invisible (NaN
                       collapses the cull rect, or submits NaN vertices); SkipNaN
                       instead joins the neighbours across the "-" the file prints.
                       An Inf sample is invisible the same way but cannot bridge.
                       Verified against the draw list, not the flag's name
                       (tmp/night5/ab_implot.sh). */
                    for(int s = 0; s < nspans; s++) {
                        norm.base = ring.p.data() + idx[s];
                        ImPlot::PlotLineG(kRecChans[i].key, recNormPoint, &norm, len[s], spec);
                    }
                    drew[i] = true;
                }
                /* Marks, not points: a stage press and a hull-size change are TIMES. */
                if(nstage > 0) {
                    ImPlotSpec ms;
                    ms.LineColor = ImVec4(1.0f, 0.75f, 0.20f, 0.70f);
                    ImPlot::PlotInfLines("stage", stage_xs, nstage, ms);
                }
                if(nseam > 0) {
                    ImPlotSpec ms;
                    ms.LineColor = ImVec4(0.55f, 0.85f, 1.0f, 0.70f);
                    ImPlot::PlotInfLines("hull size", seam_xs, nseam, ms);
                }
                /* #990: the numbers. Neither axis nor a label can carry them, so a
                   value belongs to a SAMPLE: point at the graph and the window prints
                   that sample's own readings via recFmtReading (dash and all). A click
                   pins them; ImPlot's hover text speaks in axis units, useless on a
                   0..1 y axis. */
                /* NOT ImPlot::IsPlotHovered(): SetupFinish computes it after items
                   are submitted, so mid-plot it reads LAST frame. The frame rect above
                   IS current. AllowWhenBlockedByActiveItem: implot makes the plot rect
                   the active item while held, and the plain call refuses that; with
                   the flag a release on a modal scrim still pins nothing. */
                const ImVec2 mpos = ImGui::GetMousePos();
                const bool overPlot =
                        ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem)
                        && mpos.x >= gRecFrameMin.x && mpos.x <= gRecFrameMax.x
                        && mpos.y >= gRecFrameMin.y && mpos.y <= gRecFrameMax.y;
                if(ImGui::IsMouseClicked(ImGuiMouseButton_Left) && overPlot) {
                    gRecPress = true;
                    gRecPressPos = mpos;
                    gRecWander = 0.0f;
                }
                if(gRecPress) {
                    /* How far the pointer travelled WHILE held, not end-to-end: a drag
                       out and back has panned the graph all the same. */
                    const float wx = mpos.x - gRecPressPos.x, wy = mpos.y - gRecPressPos.y;
                    gRecWander = ImMax(gRecWander, wx * wx + wy * wy);
                }
                /* A pan and a pin both begin with a left press, and implot pans on the
                   drag, so only a press that never moved counts. */
                if(gRecPress && overPlot && ImGui::IsMouseReleased(ImGuiMouseButton_Left)
                   && gRecWander <= 16.0f) {
                    gRecPress = false;
                    const int hit = recNearSample(ring, ImPlot::GetPlotMousePos().x);
                    if(hit >= 0) {
                        /* A click parks the pin on the sample under the pointer, even
                           over an existing pin -- "the same sample twice releases"
                           cannot work: once a drag parked the VIEW, implot's x range
                           moves under the cursor between frames, so the same pixel is
                           not the same sample twice (#1006). */
                        hud.rec_pinned = true;
                        hud.rec_pin = ring.at(hit).sim_t;
                        recPrintPin(ring, hit, hud.rec_chan);
                    }
                }
                /* A press whose release this block never saw (window hidden, last
                   channel toggled off, ring emptied) must not survive to pin on a
                   later, unrelated release. */
                if(!ImGui::IsMouseDown(ImGuiMouseButton_Left)) { gRecPress = false; }
                int sel = -1;
                if(hud.rec_pinned) {
                    sel = recNearSample(ring, hud.rec_pin);
                    /* The ring rolls: the pinned sample ages out and recNearSample
                       would hand back the OLDEST sample, so the readout would change
                       by itself. The pin is a copy of the sample's own sim_t, so any
                       mismatch means it is gone. */
                    if(sel < 0 || ring.at(sel).sim_t != hud.rec_pin) {
                        hud.rec_pinned = false;
                        sel = -1;
                        printf("[recwin] unpin aged_out\n");
                    }
                } else if(overPlot) {
                    /* Clamped to the nearest sample: the head prints the SAMPLE's
                       time, not the pointer's. */
                    sel = recNearSample(ring, ImPlot::GetPlotMousePos().x);
                }
                if(sel >= 0) {
                    const RecPoint &pt = ring.at(sel);
                    ImDrawList *dl = ImPlot::GetPlotDrawList();
                    /* The marker ties the numbers to a place on the graph, so a pinned
                       readout is not a caption for something else. */
                    const ImVec2 mA = ImPlot::PlotToPixels(pt.sim_t, -kRecMargin);
                    const ImVec2 mB = ImPlot::PlotToPixels(pt.sim_t, 1.0 + kRecMargin);
                    dl->AddLine(mA, mB, hud.rec_pinned ? IM_COL32(255, 255, 255, 130)
                                                       : IM_COL32(255, 255, 255, 70), 1.0f);
                    /* Rows packed in table order so the channel travels WITH its row:
                       drawing off the channel index would read unfilled slots
                       whenever channels are off. */
                    char rowTxt[kRecNumCh][48];
                    int rowCh[kRecNumCh];
                    int rows = 0;
                    for(int i = 0; i < kRecNumCh; i++) {
                        if(!hud.rec_chan[i]) { continue; }
                        char val[32];
                        recFmtReading(kRecChans[i], pt.s, val, sizeof val);
                        snprintf(rowTxt[rows], sizeof rowTxt[rows], "%s %s%s%s",
                                 kRecChans[i].key, val,
                                 kRecChans[i].unit[0] ? " " : "", kRecChans[i].unit);
                        rowCh[rows] = i;
                        rows++;
                    }
                    const float lineH = ImGui::GetTextLineHeight();
                    const float sw = 12.0f, gap = 5.0f, pad = 5.0f, colgap = 14.0f;
                    /* Columns: thirteen rows do not fit the plot's height. At most
                       three. perCol CAPS rows per column, not just column count:
                       dividing by ncol alone makes `shown` always equal `rows`, and
                       spilled text lands over the window's notes -- implot's clip rect
                       is not pushed until EndPlot (implot.cpp:2925). */
                    const float availH = (gRecFrameMax.y - gRecFrameMin.y) - 16.0f;
                    const int perCol = ImMax(1, int((availH - pad * 2) / lineH) - 1);
                    int ncol = 1;
                    while(ncol < 3 && (rows + ncol - 1) / ncol > perCol) { ncol++; }
                    const int first = ImMin((rows + ncol - 1) / ncol, perCol);
                    const int shown = ImMin(rows, first * ncol);
                    char head[64];
                    snprintf(head, sizeof head, "t=%.2f s%s", pt.sim_t,
                             hud.rec_pinned ? "  (pinned)" : "");
                    if(shown < rows) {
                        snprintf(head + strlen(head), sizeof head - strlen(head),
                                 "  (%d of %d)", shown, rows);
                    }
                    /* Widths after the head is final; the head only sets the FIRST
                       column's floor, or a three-column box is mostly empty space. */
                    float cw[kRecNumCh];
                    float wsum = 0.0f;
                    for(int c = 0; c < ncol; c++) {
                        cw[c] = c == 0 ? ImGui::CalcTextSize(head).x : 0.0f;
                        for(int r = c * first; r < shown && r < (c + 1) * first; r++) {
                            cw[c] = ImMax(cw[c], ImGui::CalcTextSize(rowTxt[r]).x);
                        }
                        wsum += cw[c];
                    }
                    const ImVec2 p0(gRecFrameMin.x + 8.0f, gRecFrameMin.y + 8.0f);
                    dl->AddRectFilled(p0,
                                      ImVec2(p0.x + pad * 2 + ncol * (sw + gap) + wsum
                                             + (ncol - 1) * colgap,
                                             p0.y + pad * 2 + (ImMin(first, rows) + 1) * lineH),
                                      IM_COL32(0, 0, 0, 150));
                    dl->AddText(ImVec2(p0.x + pad, p0.y + pad),
                                IM_COL32(235, 235, 235, 230), head);
                    for(int r = 0; r < shown; r++) {
                        const int c = r / first, k = r % first;
                        const float x = p0.x + pad + c * (sw + gap + cw[c] + colgap);
                        const float y = p0.y + pad + (k + 1) * lineH;
                        const ImU32 cc = drew[rowCh[r]]
                                ? ImGui::GetColorU32(recChanColor(rowCh[r]))
                                : IM_COL32(150, 150, 150, 140);
                        dl->AddLine(ImVec2(x, y + lineH * 0.5f),
                                    ImVec2(x + sw, y + lineH * 0.5f), cc, 3.0f);
                        dl->AddText(ImVec2(x + sw + gap, y), cc, rowTxt[r]);
                    }
                }
                ImPlot::EndPlot();
            }
            /* A ticked channel that draws nothing is otherwise indistinguishable from
               a broken graph, so the window says why it is not. */
            if(nempty > 0) {
                ImGui::TextDisabled("(%d visible channel%s had no reading in the ring)",
                                    nempty, nempty == 1 ? "" : "s");
            }
            /* The mark cap is a lie by omission if nothing says it. */
            if(nstage >= kRecMarkMax || nseam >= kRecMarkMax) {
                ImGui::TextDisabled("(only the first %d chapter marks are drawn)",
                                    kRecMarkMax);
            }
            /* The ring rolls: a graph that keeps looking continuous while the launch
               ages out is a lie by omission. */
            if(ring.count >= RecRing::Cap) {
                ImGui::TextDisabled("(the ring is full: the oldest samples age out)");
            }
        }
        /* Printed once when the window appears: a test has something to EXPECT without
           flooding the log at frame rate. */
        if(ImGui::IsWindowAppearing()) {
            const double span = ring.count > 1
                              ? ring.at(ring.count - 1).sim_t - ring.at(0).sim_t : 0.0;
            /* at=/size=: the anchor is invisible from a widget list -- a lost anchor
               silently becomes a centred window, and the only sign is the graph
               covering the map. */
            const ImVec2 wp = ImGui::GetWindowPos();
            const ImVec2 ws = ImGui::GetWindowSize();
            printf("[recwin] samples=%d span=%.0fs chans=%d marks=%d+%d at=%.0f,%.0f size=%.0f,%.0f%s%s\n",
                   ring.count, span, nvis, nstage, nseam, wp.x, wp.y, ws.x, ws.y,
                   g.rec.paused ? " paused" : "",
                   ring.count >= RecRing::Cap ? " rolling:oldest_dropped" : "");
        }
    });
}

/* --- the docking panel (#1026) --------------------------------------------- */

/* The verdict's token and sentence are ONE table on Vehicle (next to the DockSit
   enum): --dockhud-log names the same refusal, and one table keeps [dockwin]'s and
   [dockhud]'s why= the same word. The static_assert stops compiling on a new
   enumerator. */

/* Wall seconds, not sim seconds: a gauge a pilot reads would not go quiet at 100x.
   Same 2 Hz cadence as the part windows (kReadSec, #734). */
static constexpr double kDockReadSec = 0.5;

/* The largest square a window can hold for a figure that IS the panel: min of half
   the content width and half the height left after `linesBelow` rows. Floor in font
   units (GetFontSize carries DPI); below it the figure overflows and imgui gives a
   scrollbar instead of a smudge. */
static float instrumentRadius(float linesBelow) {
    const ImGuiStyle &st = ImGui::GetStyle();
    const float availW = ImGui::GetWindowWidth() - 2.0f * st.WindowPadding.x;
    const float lineH = ImGui::GetTextLineHeight() + st.ItemSpacing.y;
    const float roomH = ImGui::GetWindowHeight() - ImGui::GetCursorPosY()
                      - 2.0f * st.WindowPadding.y - linesBelow * lineH;
    return std::max(1.5f * ImGui::GetFontSize(), std::min(0.5f * availW, 0.5f * roomH));
}

/* One ring, one quantity's scale, mapped onto 0..1 of the dial radius. Log: the
   approach spans decades, and a linear axis cannot show the last metre and the
   first kilometre at once. `floorV` sits at the centre; at or below it the marker
   is simply at the centre. */
static float dialU(double value, double floorV, double decades) {
    if(value <= floorV) { return 0.0f; }
    return (float)std::min(1.0, std::log10(value / floorV) / decades);
}

/* A dashed ring (#1046). ImDrawList has no dash pattern, so this is N arcs and N gaps, and
   the count follows the CIRCUMFERENCE rather than being a constant: at the dial's minimum
   radius a fixed 24 dashes is a 5 px period, which reads as one smudged circle -- exactly the
   ambiguity the dashes exist to remove. */
static void drawDashRing(ImDrawList *dl, const ImVec2 &c, float rad, ImU32 col, float lw) {
    const float twoPi = 2.0f * (float)std::numbers::pi;
    const int dashes = std::max(8, (int)(rad / 8.0f));
    const float period = twoPi / (float)dashes;
    for(int i = 0; i < dashes; i++) {
        const float a0 = (float)i * period;
        dl->PathArcTo(c, rad, a0, a0 + period * 0.6f, 4);
        dl->PathStroke(col, false, lw);
    }
}

/* The approach dial (#1026): one radial grid, four quarter-radii rings, three
   quantities read off those radii. Log for the metre and m/s rulers, linear for
   the angle. Rulers pinned to the GATES, not round numbers (#1152), so the grid
   cannot creep under the pilot. Gate circles: DASHED = degree ruler, SOLID =
   metre ruler (#1046 -- colour is spent on gate state). Marker radius = the true
   magnitude the gate compares, BEARING = the keys' projection. Past the rim,
   markers pin and only bearing matters. A drawing, not a widget: --ui-click
   cannot reach it, which is why the same figures go into the [dockwin] line. */
static void dockApproachDial(const Vehicle::DockRead &r) {
    // Two rows of text stay under the ring: the closing speed and its clear air.
    const float R = instrumentRadius(2.0f);
    // The dial is the whole panel now, so it sits in the middle of the window.
    ImGui::SetCursorPosX((ImGui::GetWindowWidth() - 2.0f * R) * 0.5f);
    ImGui::Dummy(ImVec2(2.0f * R, 2.0f * R));
    const ImVec2 o = ImGui::GetItemRectMin();
    const ImVec2 c(o.x + R, o.y + R);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    /* Hairlines: a stroke scaled from the radius is a rope at the default size,
       and a rope hides the markers it frames. */
    const float lw = 1.0f;
    const double kc = Vehicle::kDockAlign;
    const double coneRad = acosUnit(kc);
    /* Rulers pinned to the gates (#1152): the metre ruler's floor is 1/20 of THIS
       pair's capture distance, the drift rim is kDockMaxV -- the outer ring IS the
       speed gate. Neither depends on current range, so the grid cannot creep. */
    /* The clamp is for a port shallower than 5 cm, which nothing shipped has; under
       captureRange 0.02 the header's 0.43-of-the-radius figure stops holding. */
    const double mFloor = std::max(1e-3, r.captureRange / 20.0);
    const double mDecades = 3.0;
    const double dFloor = Vehicle::kDockMaxV / 100.0;
    /* The turn rim is 20 deg (the MFD's mark). The cone circle tracks kDockAlign;
       the ruler does not. */
    const double topRad = 20.0 / 180.0 * std::numbers::pi;
    const ImU32 openCol = IM_COL32(96, 196, 118, 235);
    const ImU32 shutCol = IM_COL32(240, 126, 116, 235);
    const ImU32 pathCol = IM_COL32(250, 232, 150, 255);   // the + : the MFD's yellow cross
    const ImU32 faintCol = IM_COL32(150, 150, 158, 230);
    for(int i = 1; i <= 4; i++) {
        dl->AddCircle(c, R * 0.25f * (float)i, IM_COL32(110, 110, 120, 160), 64, lw * 0.5f);
    }
    /* The centre cross runs to the rim: it is the zero every marker is measured
       against. */
    dl->AddLine(ImVec2(c.x - R, c.y), ImVec2(c.x + R, c.y), faintCol, lw);
    dl->AddLine(ImVec2(c.x, c.y - R), ImVec2(c.x, c.y + R), faintCol, lw);
    /* The two gate halves compared with the gate's OWN operator (axisCos >=
       kDockAlign, vehicle.cpp) rather than via an acos round trip, which can land
       on the far side of the constant in the last bits. */
    const bool openA = r.axisCosA >= Vehicle::kDockAlign;
    const bool openB = r.axisCosB >= Vehicle::kDockAlign;
    // Their half of the gate, on the metre scale, floating at range*sin(kDockAlign).
    const double coneM = r.portRange * std::sin(coneRad);
    const float coneRU = std::min(1.0f, dialU(coneM, mFloor, mDecades));
    /* Two pixels of floor. Below range ~5.7 cm coneM falls under the ruler's centre value
       and a radius-0 circle would erase the cue at the one moment it matters most. */
    dl->AddCircle(c, std::max(2.0f, R * coneRU), openB ? openCol : shutCol, 64, lw);
    // My half of the gate, on the degree scale -- the dashed one, so the ruler a
    // circle belongs to is readable without a legend (the two cross at ~0.32 m).
    const float gateU = std::min(1.0f, (float)(coneRad / topRad));
    drawDashRing(dl, c, R * gateU, openA ? openCol : shutCol, lw);
    /* The distance gate: a ring at THIS pair's captureRange on the metre ruler.
       Careful: captureRange is the gap BETWEEN FACES (along-path), while this ruler
       measures distance OFF the path -- the ring is a marked threshold, not a
       boundary. The cone/capture crossing at ~1.15 m is the legible "last metres"
       cue: a pair can be axis-green and centred yet refuse purely on distance. */
    dl->AddCircle(c, R * dialU(r.captureRange, mFloor, mDecades),
                  r.shutGap ? shutCol : openCol, 64, lw);
    /* Marker RADIUS from the quantity each gate half compares, NOT hypot of the
       key projections: a marker on the projection can sit dead centred while its
       gate is shut (the dropped part lies along the nose, no key closes it).
       Where the projection collapses while the error does not, draw a 12-segment
       ring at the error's radius -- the error has no reachable bearing. Marker
       positions: +x screen = RcsRight side, -y = RcsUp side (screen y runs down). */
    const double offTrue = r.portRange * std::sin(acosUnit(r.axisCosB));   // == |off|
    const double turnTrue = acosUnit(r.axisCosA);
    const double offProj = std::hypot(r.pushRight, r.pushUp);
    const double turnProj = std::hypot(r.turnYaw, r.turnPitch);
    const float pu = dialU(offTrue, mFloor, mDecades);
    const float tu = std::min(1.0f, (float)(turnTrue / topRad));
    /* Big markers so a sub-metre move reads at a glance. Each keeps ONE colour with
       the gate state in the circles. The wiki's "x goes white inside the cone" is
       deliberately NOT followed: red is this panel's shut colour (#1026). */
    const float ths = R * 0.375f;
    const float phs = R * 0.5f;
    if(turnProj > 1e-9 || turnTrue <= 1e-9) {
        const double ux = turnProj > 1e-9 ? r.turnYaw / turnProj : 0.0;
        const double uy = turnProj > 1e-9 ? -r.turnPitch / turnProj : 0.0;
        const ImVec2 tp(c.x + tu * ux * R, c.y + tu * uy * R);
        dl->AddLine(ImVec2(tp.x - ths, tp.y - ths), ImVec2(tp.x + ths, tp.y + ths), shutCol, lw);
        dl->AddLine(ImVec2(tp.x - ths, tp.y + ths), ImVec2(tp.x + ths, tp.y - ths), shutCol, lw);
    } else {
        dl->AddCircle(c, std::max(2.0f, R * tu), shutCol, 12, lw);
    }
    if(offProj > 1e-9 || offTrue <= 1e-9) {
        const double ux = offProj > 1e-9 ? r.pushRight / offProj : 0.0;
        const double uy = offProj > 1e-9 ? -r.pushUp / offProj : 0.0;
        const ImVec2 pp(c.x + pu * ux * R, c.y + pu * uy * R);
        dl->AddLine(ImVec2(pp.x - phs, pp.y), ImVec2(pp.x + phs, pp.y), pathCol, lw);
        dl->AddLine(ImVec2(pp.x, pp.y - phs), ImVec2(pp.x, pp.y + phs), pathCol, lw);
    } else {
        dl->AddCircle(c, std::max(2.0f, R * pu), pathCol, 12, lw);
    }
    /* The velocity arrow: length on a scale whose RIM is kDockMaxV -- an arrow
       reaching the outer ring is already refused by the speed gate. Unlike the
       markers it IS the projection, on purpose: advice about motion the keys can
       counter. Drawn LAST, over the centre crosshair. */
    const double driftM = std::hypot(r.driftRight, r.driftUp);
    const float au = dialU(driftM, dFloor, 2.0);
    const double vx = driftM > 0.0 ? r.driftRight / driftM : 0.0;
    const double vy = driftM > 0.0 ? -r.driftUp / driftM : 0.0;
    const ImVec2 ap(c.x + au * vx * R, c.y + au * vy * R);
    if(au > 0.0f) {
        const ImU32 velCol = IM_COL32(232, 196, 92, 255);
        dl->AddLine(c, ap, velCol, lw);
        /* A two-stroke head; AddTriangle would fill, and a filled head reads as a place. */
        const float hl = R * 0.07f;
        dl->AddLine(ap, ImVec2(ap.x - (float)(vx * hl) + (float)(vy * hl * 0.6),
                               ap.y - (float)(vy * hl) - (float)(vx * hl * 0.6)),
                    velCol, lw);
        dl->AddLine(ap, ImVec2(ap.x - (float)(vx * hl) - (float)(vy * hl * 0.6),
                               ap.y - (float)(vy * hl) + (float)(vx * hl * 0.6)),
                    velCol, lw);
    }
}

/* A point on the card. `relDeg` is a compass bearing (0 = north, equirect.h's
   basis) already turned by the card's rotation -- callers pass `bearing -
   heading`, so the top of the card is the nose. Screen y runs DOWN, so 0 deg is
   up: x = sin, y = -cos. Flip that and every number stays right while the card
   shows east on the wrong side -- hence the [hsi] line logs resolved POINTS. */
static ImVec2 hsiAt(const ImVec2 &c, float rad, double relDeg, double frac) {
    const double a = relDeg * (std::numbers::pi / 180.0);
    return ImVec2(c.x + rad * (float)frac * (float)std::sin(a),
                  c.y - rad * (float)frac * (float)std::cos(a));
}

/* Bank pointer travel cap, deg. Past it the pointer pins: a full-circle pointer
   would sit back on the index at 360 and read as wings level. Scale is ruled to
   60; 70 leaves travel past the last tick without reaching the index. */
static constexpr double kRollLimitDeg = 70.0;

/* Where the rose's cardinal letters ride, as a fraction of the card radius: the
   letters and the off-scale chevrons must agree on it. */
static constexpr float kLetterFrac = 0.62f;

/* What the card put on screen, in the pixels the draw calls used: a BEARING and a
   SIDE are two different claims, and a mirrored card is invisible from bearings
   alone. flight/1243-b and flight/1253-a compare these against the figures they
   were drawn from. */
struct HsiDrawn {
    bool card = false;      // a card went up at all (false on a refusal)
    float cx = 0.0f, cy = 0.0f, rad = 0.0f;
    bool rose = false;      // the compass half: rose, letters, course needle, crab dot
    bool roll = false;      // the bank pointer
    double rollPtr = 0.0;   // its bearing right of the index, capped at kRollLimitDeg
    double rollX = 0.0;     // and where that landed, offset from the card's centre
    bool lat = false;       // the localizer bar went up at all (false = struck out: the strip
                            // has no measurable end -- #1287)
    double latX = 0.0;      // the localizer bar, offset from the centre
    bool latOff = false;    // ...and whether it is past the edge because it was CLAMPED (#1255)
    double latOffX = 0.0;   // the outermost off-scale chevron's apex, same origin as latX
    int latOffN = 0;        // how many chevrons went up
    bool glide = false;     // the glidescope bar (false = struck out: no funnel, or one that
                            // stopped reaching this hull -- #1341; funnel= says which)
    double glideY = 0.0;
    bool glideOff = false;  // ditto for the horizontal bar -- the common case, not the rare one
    double glideOffY = 0.0;
    int glideOffN = 0;
    bool crab = false;      // the drift dot (false below hsi::kTrackFloorMps)
    double crabX = 0.0, crabY = 0.0;
    bool place = false;     // the place lozenge on the rose (#1286), absent near the deck
    double placeX = 0.0, placeY = 0.0;
    bool eta = false;       // the ETA corner showed a clock time (#1347)
    double etaSec = -1.0;   // the estimate behind it, sim seconds; -1 = there was none, drawn or not
    char etaTxt[16] = "";   // exactly what the corner said ("07:21+1")
    bool distOk = false;    // the distance corner went up (it goes up on every measured card)
    char distTxt[32] = "";  // exactly what it said ("6.2 km", "17.0 Mm") -- #1285's shown range,
                            // the larger of the line and the ground, spelled as the pilot reads it
};

/* The card (#1253), drawn not printed:
   rose    compass ring at 0.86 R, heading-up (g.hud.view.heading).
   roll    bezel scale + pointer; + = rolled right (sign MEASURED).
   course  the strip's LINE at landHdgDeg - heading, headed at NEITHER (#1286).
           Stroke weight carries the approached end; equal weight when measure()
           refuses the pick (#1287), or the card swaps halves at the abeam crossing.
   place   lozenge on the rose ring at bearDeg - heading, target green: the
           direction the strip LIES, not the way a landing is flown (#1286).
           Absent within hsi::kBearFloorM of the reference point.
   bars    localizer + glidescope in a box at 0.30 R, FLY TO THE NEEDLE.
   marks   chevrons outside the box, one per doubling past full scale (#1255).
   crab    ground-track dot in the HULL's plane (#1289); below kTrackFloorMps.
   DME     bottom-left corner, off both instrument axes. */
// The ETA corner's day cap is calendar.h's kEtaMaxClockDays, named there so the tests
// pin the same figure the card prints.

static HsiDrawn drawHsiCard(Game &g, const hsi::Read &h, double needleLat,
                            double needleGlide) {
    HsiDrawn drawn;
    drawn.card = true;
    const float R = instrumentRadius(0.0f);   // the distance is drawn INSIDE the card
    ImGui::SetCursorPosX((ImGui::GetWindowWidth() - 2.0f * R) * 0.5f);
    ImGui::Dummy(ImVec2(2.0f * R, 2.0f * R));
    const ImVec2 o = ImGui::GetItemRectMin();
    const ImVec2 c(o.x + R, o.y + R);
    drawn.cx = c.x; drawn.cy = c.y; drawn.rad = R;
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const float lw = 1.0f;
    const double r2d = 180.0 / std::numbers::pi;
    const double hdg = g.hud.view.heading * r2d;
    const double rollDeg = g.hud.view.roll * r2d;
    /* render.cpp builds those from vectors that become PARALLEL when the nose
       points at the local vertical: normalize() answers NaN, and a NaN into
       AddTriangleFilled or the [hsi] token breaks the row -- so a non-finite
       angle gets no mark. The finite-but-noisy state just short of that is an
       open issue, not fixed by a threshold invented here. */
    const bool roseOk = std::isfinite(hdg);
    drawn.rose = roseOk;
    const ImU32 roseCol = IM_COL32(170, 175, 184, 235);
    const ImU32 faintCol = IM_COL32(120, 122, 130, 200);
    const ImU32 courseCol = IM_COL32(250, 232, 150, 255);   // the docking dial's yellow
    const ImU32 courseFaint = IM_COL32(250, 232, 150, 120); // ...the end not being flown
    /* The target's own green (kTargetRgb255, shared with main.cpp's billboard): the
       lozenge must be unmistakably the SAME target as the square out the window
       (#1286). */
    const ImU32 placeCol = IM_COL32(kTargetRgb255[0], kTargetRgb255[1], kTargetRgb255[2], 255);
    const ImU32 barCol = IM_COL32(240, 242, 245, 255);
    const ImU32 shadowCol = IM_COL32(0, 0, 0, 190);
    /* One glyph measure for the whole card: the letters' gate and centring, and
       the chevrons' stopping distance, need the same text metrics. */
    const ImVec2 nsz = ImGui::CalcTextSize("N");

    // The bezel, which is what the roll scale below is ruled against.
    dl->AddCircle(c, R, faintCol, 96, lw);

    /* The roll scale, ruled to +-60 of bank; the pointer travels to kRollLimitDeg. */
    for(int d : {-60, -45, -30, -20, -10, 10, 20, 30, 45, 60}) {
        dl->AddLine(hsiAt(c, R, d, 1.0), hsiAt(c, R, d, d % 30 == 0 ? 0.88 : 0.93),
                    roseCol, lw);
    }
    dl->AddTriangleFilled(hsiAt(c, R, -2.4, 1.0), hsiAt(c, R, 2.4, 1.0),
                          hsiAt(c, R, 0.0, 0.905), barCol);
    if(std::isfinite(rollDeg)) {
        const double rollPtr = std::clamp(rollDeg, -kRollLimitDeg, kRollLimitDeg);
        const ImVec2 pt = hsiAt(c, R, rollPtr, 0.83);
        dl->AddTriangleFilled(hsiAt(c, R, rollPtr - 2.2, 0.90),
                              hsiAt(c, R, rollPtr + 2.2, 0.90), pt, barCol);
        drawn.roll = true;
        drawn.rollPtr = rollPtr;
        drawn.rollX = (double)pt.x - c.x;
    }

    /* Everything here is a bearing turned by the heading: with no usable heading
       the card keeps its bezel, deviation box and bars (they answer about the
       strip, not the nose) and loses the rose rather than drawing one from noise. */
    if(roseOk) {
        /* Ticks 30 deg apart, longer at the cardinals. */
        const float roseR = R * 0.86f;
        dl->AddCircle(c, roseR, roseCol, 96, lw);
        for(int d = 0; d < 360; d += 30) {
            const double rel = (double)d - hdg;
            dl->AddLine(hsiAt(c, roseR, rel, 1.0),
                        hsiAt(c, roseR, rel, d % 90 == 0 ? 0.90 : 0.95), roseCol, lw);
        }
        /* The letters sit INSIDE the tick ends, upright. The gate is geometry from
           CalcTextSize, not a magic radius, so it stays true at any ui_scale
           (#116 is the same mistake in the Docking window's rows). */
        if(R * (0.86f * 0.90f - kLetterFrac) >= nsz.y * 0.5f) {
            static const char *const kCard[4] = {"N", "E", "S", "W"};
            for(int i = 0; i < 4; i++) {
                const ImVec2 p = hsiAt(c, R, (double)i * 90.0 - hdg, kLetterFrac);
                const ImVec2 tl(p.x - nsz.x * 0.5f, p.y - nsz.y * 0.5f);
                dl->AddText(ImVec2(tl.x + 1.0f, tl.y + 1.0f), shadowCol, kCard[i]);
                dl->AddText(tl, roseCol, kCard[i]);
            }
        }

        /* The strip's LINE, headed at neither (#1286): stroke weight carries which
           end measure() chose. */
        const double relCourse = h.landHdgDeg - hdg;
        if(h.endOk) {
            dl->AddLine(hsiAt(c, R, relCourse + 180.0, 0.80), c, courseFaint, lw);
            dl->AddLine(c, hsiAt(c, R, relCourse, 0.80), courseCol, lw + 0.5f);
        } else {
            /* The LINE survives (azimuth measurable from 650 km) but #1287 refuses
               the end pick: equal weight, or the card swaps halves at the abeam
               crossing -- the "sim changed its mind" this ticket was filed from. */
            dl->AddLine(hsiAt(c, R, relCourse + 180.0, 0.80), hsiAt(c, R, relCourse, 0.80),
                        courseCol, lw);
        }

        if(h.placeOk) {
            /* Open lozenge straddling the rose ring at the bearing the deck lies.
               Square on its points, not a dot: the crab dot inside is round and
               yellow and the two must not trade places at a glance. Half-diagonals
               equal -- `side` turns the along-ring length into the angle it
               subtends, so the mark is the same size at every ui_scale. It rides
               ON the ring (it belongs to the rose), drawn after the ticks in a
               colour nothing else wears, so it wins where they cross. */
            const double rel = h.bearDeg - hdg;
            const float dd = R * 0.032f;             // half the along-ring diagonal, in px
            const double side = (double)dd / (double)roseR * r2d;
            const ImVec2 p1 = hsiAt(c, roseR + dd, rel, 1.0f);
            const ImVec2 p2 = hsiAt(c, roseR, rel + side, 1.0f);
            const ImVec2 p3 = hsiAt(c, roseR - dd, rel, 1.0f);
            const ImVec2 p4 = hsiAt(c, roseR, rel - side, 1.0f);
            dl->AddLine(p1, p2, placeCol, lw + 1.0f);
            dl->AddLine(p2, p3, placeCol, lw + 1.0f);
            dl->AddLine(p3, p4, placeCol, lw + 1.0f);
            dl->AddLine(p4, p1, placeCol, lw + 1.0f);
            drawn.place = true;
            const ImVec2 mid = hsiAt(c, roseR, rel, 1.0f);   // the p1/p3 midpoint, on the ring
            drawn.placeX = (double)mid.x - c.x;
            drawn.placeY = (double)mid.y - c.y;
        }
    }

    /* The deviation box and its half-scale dots. The box IS the ruler: full deflection is
       the bar on its edge, which is hsi::kCourseDeg across and hsi::kGlideCdiDeg up/down
       (hsi.h puts both scales and the clamping in one place so they have a unit test). */
    const float CB = R * 0.30f;
    dl->AddRect(ImVec2(c.x - CB, c.y - CB), ImVec2(c.x + CB, c.y + CB), faintCol,
                0.0f, 0, lw);
    for(int s = -1; s <= 1; s += 2) {
        dl->AddCircleFilled(ImVec2(c.x + (float)s * CB * 0.5f, c.y), 1.5f, faintCol);
        dl->AddCircleFilled(ImVec2(c.x, c.y + (float)s * CB * 0.5f), 1.5f, faintCol);
    }
    /* FLY TO THE NEEDLE: each bar sits on the side you steer TOWARD. hsi's needle
       helpers hand over the signs already folded. The bar's position is computed
       ONCE into latX/glideY and both the draw and the [hsi] line use it, so the
       log says where the bar IS -- a mirrored draw shows as a sign change there. */
    if(h.endOk) {
        const float latX = c.x + (float)needleLat * CB;
        dl->AddLine(ImVec2(latX, c.y - CB), ImVec2(latX, c.y + CB), barCol, lw + 1.0f);
        drawn.lat = true;
        drawn.latX = (double)latX - c.x;
    } else {
        /* #1287: no measurable end, so no side -- the centreline is a LINE out from
           the deck, while the bar answers which way to move OFF it, which needs an
           end. Slashed with the SAME diagonal as a refused glidescope, so two
           refused axes are one struck-out box, not an X. The latch goes with the
           bar (#1272). */
        g.hud.hsi_off_lat.reset();
        dl->AddLine(ImVec2(c.x - CB, c.y + CB), ImVec2(c.x + CB, c.y - CB), roseCol, lw + 1.0f);
    }
    /* endOk joins glideOk because a funnel belongs to an END (#1287). Honest note:
       no hull in the shipped corpus can reach the term -- the reach floor strikes
       this axis abreast first (every shipped runway is 900 m) -- but the term
       states the rule ("metres above THIS threshold's path") instead of resting
       on an inequality #1285 could move. */
    if(h.glideOk && h.endOk) {
        const float glideY = c.y + (float)needleGlide * CB;
        dl->AddLine(ImVec2(c.x - CB, glideY), ImVec2(c.x + CB, glideY), barCol, lw + 1.0f);
        drawn.glide = true;
        drawn.glideY = (double)glideY - c.y;
    } else {
        /* This axis has no answer: no funnel authored, a tangent-plane funnel that
           stopped reaching this hull (#1341), or the hull abreast of the strip
           (#1287) -- funnel= in [hsi] says which. Slashed corner to corner, never
           left blank: a line through the middle is exactly what a bar on the path
           looks like. The latch goes with the bar (#1272): the axis stopped
           measuring, so a latched answer must not keep emphasising. */
        g.hud.hsi_off_glide.reset();
        dl->AddLine(ImVec2(c.x - CB, c.y + CB), ImVec2(c.x + CB, c.y - CB), roseCol, lw + 1.0f);
    }
    /* Past the edge (#1255): beyond full scale 2 deg and 63 deg are the same
       picture, so N chevrons go OUTSIDE the box, one per doubling of the error
       (hsi::chevronCount), in the bar's own colour. Only the clamped case gets
       them. The stack is capped by WHAT FITS (the cardinal letters ride at
       kLetterFrac) as well as by the law's number, and the standoff cg is floored
       on the pen (2.5 px), not on the card -- CB shrinks when the window does, lw
       does not. */
    const float ca = CB * 0.10f, cg = std::max(CB * 0.16f, ca + 2.5f);
    const float pitch = 2.0f * ca;
    const int room = 1 + (int)((R * kLetterFrac - std::max(nsz.x, nsz.y) * 0.5f - 1.0f
                                - CB - cg) / pitch);
    /* Counts from the game's latched OffScale (#1272), not hsi::chevronCount
       directly: past full scale a direct count blinks at the control loop's
       period. `room` still caps what fits. */
    const int latN = h.endOk
                   ? std::min(g.hud.hsi_off_lat.mark(hsi::deflectLat(h)), room) : 0;
    if(latN > 0) {
        const float s = needleLat >= 0.0 ? 1.0f : -1.0f;
        for(int i = 0; i < latN; i++) {
            const float gx = c.x + s * (CB + cg + i * pitch);
            dl->AddLine(ImVec2(gx - s * ca, c.y - ca), ImVec2(gx, c.y), barCol, lw + 1.0f);
            dl->AddLine(ImVec2(gx, c.y), ImVec2(gx - s * ca, c.y + ca), barCol, lw + 1.0f);
        }
        drawn.latOff = true;
        drawn.latOffX = (double)(c.x + s * (CB + cg + (latN - 1) * pitch)) - c.x;
        drawn.latOffN = latN;
    }
    const int glideN = drawn.glide
                     ? std::min(g.hud.hsi_off_glide.mark(hsi::deflectGlide(h)), room) : 0;
    if(glideN > 0) {
        const float s = needleGlide >= 0.0 ? 1.0f : -1.0f;
        for(int i = 0; i < glideN; i++) {
            const float gy = c.y + s * (CB + cg + i * pitch);
            dl->AddLine(ImVec2(c.x - ca, gy - s * ca), ImVec2(c.x, gy), barCol, lw + 1.0f);
            dl->AddLine(ImVec2(c.x, gy), ImVec2(c.x + ca, gy - s * ca), barCol, lw + 1.0f);
        }
        drawn.glideOff = true;
        drawn.glideOffY = (double)(c.y + s * (CB + cg + (glideN - 1) * pitch)) - c.y;
        drawn.glideOffN = glideN;
    }

    if(roseOk && h.tracking) {
        const ImVec2 cp = hsiAt(c, R, h.trackDeg - hdg, 0.78);
        dl->AddCircleFilled(cp, 2.2f, courseCol, 12);
        drawn.crab = true;
        drawn.crabX = (double)cp.x - c.x;
        drawn.crabY = (double)cp.y - c.y;
    }

    /* The hull's own mark, drawn LAST: every needle says where the strip is RELATIVE
       to it, so nothing may sit on top. Fixed to the screen. */
    const float aw = R * 0.20f, ad = R * 0.055f;
    dl->AddLine(ImVec2(c.x - aw, c.y), ImVec2(c.x + aw, c.y), barCol, lw + 1.0f);
    dl->AddLine(ImVec2(c.x - aw, c.y), ImVec2(c.x - aw, c.y + ad), barCol, lw + 1.0f);
    dl->AddLine(ImVec2(c.x + aw, c.y), ImVec2(c.x + aw, c.y + ad), barCol, lw + 1.0f);
    dl->AddLine(ImVec2(c.x, c.y - aw * 0.7f), ImVec2(c.x, c.y + aw * 0.6f), barCol, lw + 1.0f);

    /* The distance: the one figure that cannot be drawn to scale. It sits OUTSIDE
       the bezel, bottom-left -- the one part of the card no needle, mark or letter
       enters (bottom-centre is on the glidescope axis and the chevrons run out
       along it; diagonals meet the turning cardinals). Below rad=24 the number's
       own line does not fit -- recorded as #1273, not fudged. Dark copy under it:
       AddText has no outline. */
    /* The larger of the straight line and the ground distance (#1285): the chord on
       every approach, the map's figure on a leg long enough for the line to run
       under the planet. The string goes into HsiDrawn and out on [hsi], the way
       etaTxt does, so a case can hold the PAINTED figure to the row's numbers. */
    fmt_dist(hsi::shownRangeM(h), drawn.distTxt, sizeof drawn.distTxt);
    drawn.distOk = true;
    const ImVec2 ds = ImGui::CalcTextSize(drawn.distTxt);
    const ImVec2 dp(o.x + 2.0f, o.y + 2.0f * R - 2.0f - ds.y);
    dl->AddText(ImVec2(dp.x + 1.0f, dp.y + 1.0f), shadowCol, drawn.distTxt);
    dl->AddText(dp, barCol, drawn.distTxt);

    /* The ETA (#1347): the distance's own figure over the rate that distance is
       shrinking -- nothing about the flight is predicted, because a card that
       knows one speed and one range can say "if this keeps up" and nothing more
       honest. Clock time, not the span; Home's calendar, like the HUD's clock row.
       No estimate -> "--" rather than blank: not closing is what a pilot most
       looks here for. When the two strings would overlap the ETA is the one that
       goes off (the distance is the older figure); only inside #1273's band. */
    const double eta = hsi::etaSeconds(h);
    const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
    char etaTxt[16] = "";
    const bool etaOk = eta >= 0.0
                    && fmt_cal_eta(cal, g.time, eta, kEtaMaxClockDays, etaTxt,
                                   sizeof etaTxt);
    if(!etaOk) { snprintf(etaTxt, sizeof etaTxt, "--"); }
    if(eta >= 0.0) { drawn.etaSec = eta; }
    const ImVec2 es = ImGui::CalcTextSize(etaTxt);
    if(es.x + ds.x + 8.0f <= 2.0f * R) {
        const ImVec2 ep(o.x + 2.0f * R - 2.0f - es.x, o.y + 2.0f * R - 2.0f - es.y);
        /* A refusal is quieter than a figure: the corner has to say something for the pair to
           stay put, but it must not read as a number at a glance. */
        const ImU32 col = etaOk ? barCol : faintCol;
        dl->AddText(ImVec2(ep.x + 1.0f, ep.y + 1.0f), shadowCol, etaTxt);
        dl->AddText(ep, col, etaTxt);
        if(etaOk) {
            drawn.eta = true;
            snprintf(drawn.etaTxt, sizeof drawn.etaTxt, "%s", etaTxt);
        }
    }
    return drawn;
}

/* The HSI window (#1243, its own window since #1253): every figure comes out of
   hsi::measure(), the one pure answer tests/test_hsi.cpp pins, so what a pilot
   sees cannot disagree with what a case asserts. Even the needle scales are applied
   there (hsi::needleLat/needleGlide): a draw call is out of a unit test's reach. */
static void drawHsiBlock(Game &g, Vehicle *a, StaticBuilding *nav) {
    const hsi::Read h = hsi::situation(a, nav, g.time);
    /* Named pair: the active hull changes under this window, and bare figures would
       describe whichever hull is drawn rather than the one the player picked. */
    uiText("%s -> %s", a->displayName().c_str(),
           nav ? nav->display_name.c_str() : "(no ground target)");
    /* Needles from hsi.h, not arithmetic here: they carry the scales and the FLY TO
       THE NEEDLE sign folding, and a draw call is out of tests/test_hsi.cpp's reach. */
    const double needleLat = hsi::needleLat(h);
    const double needleGlide = hsi::needleGlide(h);
    /* #1272: the off-scale latches belong to THIS nav target -- a held answer only
       means something about the thing it measured, so a new strip starts clean. */
    if(g.hud.hsi_off_nav != nav || h.why != hsi::Read::Measured) {
        g.hud.hsi_off_nav = nav;
        g.hud.hsi_off_lat.reset();
        g.hud.hsi_off_glide.reset();
    }
    HsiDrawn drawn;
    if(h.why != hsi::Read::Measured) {
        /* A refusal in words: an empty panel reads as broken, and a card at its
           defaults would read as a centred approach. */
        uiText("%s", hsi::whySentence(h.why));
    } else {
        drawn = drawHsiCard(g, h, needleLat, needleGlide);
    }
    /* Same 2 Hz cadence as the docking panel (#734): a printed line is the only way
       a case can EXPECT a number a pilot saw. Only while the window is open and
       only under --hsi-log. at=/size= is the anchor pin (#1026); the width gate
       keeps a pre-anchor placeholder rect out of it. */
    if(g.args.hsi_log
       && ImGui::GetTime() >= g.hud.hsi_next_read
       && ImGui::GetWindowSize().x > 64.0f) {
        g.hud.hsi_next_read = ImGui::GetTime() + kDockReadSec;
        const ImVec2 wp = ImGui::GetWindowPos();
        const ImVec2 wsz = ImGui::GetWindowSize();
        /* [hsi] row tokens, the only bridge between the picture and a case:
           viewhdg=/roll= DASH instead of nan (a nan token drops the row from the
           case parser). cdil=/cdig= are the needles as fractions of the box's
           half-width, signed FLY TO THE NEEDLE. latx=/glidy=/rollx=/crab= are
           those marks as the PIXELS actually drawn -- a mirrored bar moves these
           and nothing else. osln/osgn (#1255) are the latched chevron counts
           (#1272): the only way to tell "on the edge" from "past the edge".
           bear= the way to the strip; hdg= the way a landing is FLOWN -- 97 deg
           apart on the Earth leg #1286 was filed from. funnel= authored /
           outofreach / none (#1341): out there glide=/cdig=/glidy= dash, but
           above=/path= do NOT -- they measure the tangent plane. eta_at= is what
           the corner ACTUALLY said; t= the sim instant the row was painted. */
        char trk[48] = "";
        if(h.tracking) { snprintf(trk, sizeof trk, " track=%+.2f trk=%.1f", h.trackErrDeg, h.trackDeg); }
        const double viewHdgDeg = g.hud.view.heading * 180.0 / std::numbers::pi;
        const double viewRollDeg = g.hud.view.roll * 180.0 / std::numbers::pi;
        char hdgs[24], rolls[24];
        if(std::isfinite(viewHdgDeg)) { snprintf(hdgs, sizeof hdgs, "%+.1f", viewHdgDeg); }
        else { snprintf(hdgs, sizeof hdgs, "-"); }
        if(std::isfinite(viewRollDeg)) { snprintf(rolls, sizeof rolls, "%+.1f", viewRollDeg); }
        else { snprintf(rolls, sizeof rolls, "-"); }
        char cdils[16] = "-", cdigs[16] = "-", ctors[32] = "-", rads[16] = "-";
        char latxs[16] = "-", glidys[16] = "-", ptrs[16] = "-", rollxs[16] = "-";
        char glides[16] = "-", funnels[16] = "none", ends[16] = "-";
        char oslaxs[16] = "-", osglys[16] = "-", oslns[16] = "-", osgns[16] = "-";
        char crabs[32] = "-";
        char bears[16] = "-", places[32] = "-";
        char etas[24] = "-", etats[16] = "-";
        char dists[32] = "-";
        if(drawn.distOk) { snprintf(dists, sizeof dists, "%s", drawn.distTxt); }
        if(drawn.etaSec >= 0.0) { snprintf(etas, sizeof etas, "%.1f", drawn.etaSec); }
        if(drawn.eta) { snprintf(etats, sizeof etats, "%s", drawn.etaTxt); }
        if(h.placeOk) { snprintf(bears, sizeof bears, "%+.1f", h.bearDeg); }
        /* funnel= tokens are hsi::funnelToken's, shared with [gatehud] (#1345) so the
           two cannot say different things about the same strip. glide= follows the
           BAR, not the flag: it prints only where a bar went up, so the figure and
           the pixel cannot disagree about whether the axis was answered. */
        snprintf(funnels, sizeof funnels, "%s", hsi::funnelToken(h));
        /* end= (#1287): "chosen" or "abeam" -- within hsi::kEndChoiceDeg of the deck's
           abeam line, where picking a threshold is finer than the card's own hair. */
        if(h.why == hsi::Read::Measured) {
            snprintf(ends, sizeof ends, "%s", hsi::endToken(h));
        }
        if(drawn.glide) { snprintf(glides, sizeof glides, "%+.1f", h.glideErr); }
        if(drawn.card) {
            snprintf(ctors, sizeof ctors, "%.0f,%.0f", drawn.cx, drawn.cy);
            snprintf(rads, sizeof rads, "%.0f", drawn.rad);
            /* Pixel and fraction both follow the BAR: a figure for a struck-out axis
               would be the log claiming something the card refused to draw (#1287). */
            if(drawn.lat) {
                snprintf(latxs, sizeof latxs, "%+.0f", drawn.latX);
                snprintf(cdils, sizeof cdils, "%+.2f", needleLat);
            }
            if(drawn.glide) {
                snprintf(glidys, sizeof glidys, "%+.0f", drawn.glideY);
                snprintf(cdigs, sizeof cdigs, "%+.2f", needleGlide);
            }
            /* Apex from the same variable the outermost AddLine was handed (#1255),
               not its sign re-derived: the pixel is the claim, and the count makes
               the mark's length visible to a case. */
            if(drawn.latOff) { snprintf(oslaxs, sizeof oslaxs, "%+.0f", drawn.latOffX); snprintf(oslns, sizeof oslns, "%d", drawn.latOffN); }
            if(drawn.glideOff) { snprintf(osglys, sizeof osglys, "%+.0f", drawn.glideOffY); snprintf(osgns, sizeof osgns, "%d", drawn.glideOffN); }
            if(drawn.roll) {
                snprintf(ptrs, sizeof ptrs, "%+.1f", drawn.rollPtr);
                snprintf(rollxs, sizeof rollxs, "%+.0f", drawn.rollX);
            }
            if(drawn.crab) {
                snprintf(crabs, sizeof crabs, "%+.0f,%+.0f", drawn.crabX, drawn.crabY);
            }
            if(drawn.place) {
                snprintf(places, sizeof places, "%+.0f,%+.0f", drawn.placeX, drawn.placeY);
            }
        }
        printf("[hsi] ship=\"%s\" pad=\"%s\" why=%s dist=%.1f arc=%.1f along=%.1f across=%+.1f"
               " above=%+.1f off=%+.2f path=%+.2f glide=%s hdg=%+.1f rwy=%d"
               " clos=%+.2f gclo=%+.2f sink=%+.2f%s viewhdg=%s roll=%s rollptr=%s cdil=%s cdig=%s"
               " ctr=%s rad=%s latx=%s glidy=%s rollx=%s crab=%s"
               " at=%.0f,%.0f size=%.0f,%.0f oslax=%s osgly=%s osln=%s osgn=%s"
               " bear=%s place=%s funnel=%s end=%s disttxt=\"%s\" eta=%s eta_at=%s t=%.1fs\n",
               a->displayName().c_str(), nav ? nav->display_name.c_str() : "",
               hsi::whyToken(h.why), h.dist, h.arcM, h.along, h.across, h.above,
               h.offCourseDeg, h.pathDeg, glides, h.landHdgDeg, h.designation,
               h.closing, h.groundClosing, h.sink, trk, hdgs, rolls, ptrs, cdils, cdigs,
               ctors, rads, latxs, glidys, rollxs, crabs, wp.x, wp.y, wsz.x, wsz.y,
               oslaxs, osglys, oslns, osgns, bears, places, funnels, ends, dists, etas, etats,
               g.time);
    }
}

void drawUIHsi(Game &g) {
    drawWin(g, W_Hsi, [&] {
        Vehicle *a = g.ship;
        if(a == nullptr) { uiTextDisabled("(no hull selected)"); return; }
        /* The card turns with g.hud.view, so it needs the readout windows' stale-
           snapshot guard (#790): a hull switched under this window would otherwise
           draw last frame's heading on top of this frame's strip. */
        syncShipView(g);
        drawHsiBlock(g, a, g.hsiSite());
    });
}

void drawUIDock(Game &g) {
    drawWin(g, W_Dock, [&] {
        Vehicle *a = g.ship;
        if(a == nullptr) { uiTextDisabled("(no hull selected)"); return; }
        /* One question, one answer: the strip is picked in the TARGET window (#1243)
           and read by the HSI (#1253). This panel used to become a landing readout on
           a ground target; now it has nothing to plot and says so via the verdict. */
        /* One answer, from the same pass the dock gate runs (Vehicle::dockSituation),
           so what the dial draws is what the gate measured, not a second opinion. */
        const Vehicle::DockSit s = a->dockSituation();
        /* #1039: GO is the one verdict this panel cannot get by asking -- a mate
           consumes the intent and the gate acts before the window draws (#1040), so
           the honest answer afterwards is NoArm. Game::dockedJustNow hands the fact
           over instead, shown only on the signature a mate leaves behind. */
        std::string matedWith;
        const bool justMated = s.why == Vehicle::DockSit::NoArm
                            && g.dockedJustNow(a, matedWith);
        constexpr double rad2deg = 180.0 / std::numbers::pi;
        /* The figures as THIS player's keys would fix them: the dial's contract is
           POSITIVE MEANS THE KEY BESIDE THE MARKER, and tick.cpp puts flip_yaw /
           flip_pitch between the key and the stick, so the inversion lands HERE --
           Vehicle::dockRead stays setting-free geometry. */
        Vehicle::DockRead d = s.read;
        if(g.flip_yaw) { d.turnYaw = -d.turnYaw; }
        if(g.flip_pitch) { d.turnPitch = -d.turnPitch; }
        /* The RELATIVE spin: both hulls turning the same way is not a problem, one
           turning is un-dockable. Subtracting is legal because dockSituation()
           refuses OtherFrame before measuring. NOT the flight panel's "Angular rate"
           row, which is spin in the hull's OWN frame (#1041). */
        const double twistDeg = s.b != nullptr
            ? glm::degrees(glm::length(a->hullAngVel() - s.b->hullAngVel())) : 0.0;
        /* The dial is the window: a pilot flies the ring, the x and the plus. Text
           stays ONLY for states with no port-to-port line to plot, where an empty
           panel would read as broken rather than as a refused dock (#1026). */
        if(!s.read.measurable) {
            /* Named: the active hull changes under the window, and bare words would
               describe a hull nobody selected. */
            /* The arrow names the INTENT, so it keeps saying "(no target)" after a
               mate; the mate is said by name on the verdict line below. */
            uiText("%s -> %s", a->displayName().c_str(),
                   s.b ? s.b->displayName().c_str() : "(no target)");
            if(s.arm != nullptr && s.target != nullptr) {
                uiTextDisabled("%s -> %s", s.arm->def->name.c_str(),
                               s.target->def->name.c_str());
            }
            /* No Mass case here on purpose: dockSituation() only reaches the #583 mass door
               after a measurable read, so an unmeasurable pair cannot be refused on mass. */
            if(justMated) {
                /* Past tense on purpose: dockWhySentence(Go) is written for the tick the
                   gate is acting on, which is the one tick this panel never gets to draw. */
                uiText("GO: %s mated with %s", a->displayName().c_str(), matedWith.c_str());
            } else {
                uiText("%s", Vehicle::dockWhySentence(s.why));
            }
            if(s.why == Vehicle::DockSit::MyRails || s.why == Vehicle::DockSit::TargetRails) {
                /* The rails are a warp switch, so name the threshold the game tests
                   (time_accel >= kRailsWarp), not a rung on the 1/10/100 ladder. */
                uiTextDisabled("(rails warp is %dx or more: nothing docks there)", kRailsWarp);
            }
        } else {
            if(!s.massWhy.empty()) {
                /* The one refusal with no ruler to put it on: the #583 mass door has no
                   figure on the dial, and dockWhySentence(Mass) is empty because the game
                   already wrote a better sentence. Print it above the drawing rather than
                   hand the player a normal-looking dial and silence. */
                uiText("%s", s.massWhy.c_str());
            }
            dockApproachDial(d);
            /* The speed gate's figure has no ruler of its own: how fast the ports move past
               each other, which is what the gate compares against Vehicle::kDockMaxV. The
               colour comes from the same shut flag the gate set, so a red number cannot
               disagree with a dock that happened -- or did not. */
            char spd[32];
            snprintf(spd, sizeof spd, "v_rel %.2f m/s", s.read.relSpeed);
            // Ten pixels of clear air between the rim and the figure, so the rim reads as
            // the end of the ruler rather than as the line of text under it.
            ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 10.0f);
            ImGui::SetCursorPosX((ImGui::GetWindowWidth() - ImGui::CalcTextSize(spd).x) * 0.5f);
            if(s.read.shutSpeed) {
                ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(226, 96, 84, 255));
            }
            uiText("%s", spd);
            if(s.read.shutSpeed) {
                ImGui::PopStyleColor();
            }
        }
        /* One live line at 2 Hz (kDockReadSec), only while the window is open and
           behind --dock-log (#1274): a printed line is the only way a test can EXPECT
           a number a pilot saw; in the MEASURED state the figures exist only as dial
           deflections. Units stay out (as in [recwin]). at=/size= pin the anchor --
           a lost `.below` anchor silently centres -- and the width gate keeps a
           pre-anchor placeholder rect out of the line. */
        if(g.args.dock_log
           && ImGui::GetTime() >= g.hud.dock_next_read
           && ImGui::GetWindowSize().x > 64.0f) {
            g.hud.dock_next_read = ImGui::GetTime() + kDockReadSec;
            const ImVec2 wp = ImGui::GetWindowPos();
            const ImVec2 wsz = ImGui::GetWindowSize();
            /* The line prints what the window SAYS: a latched mate reads why=go with
               the absorbed hull in b=. b= is the OTHER HALF OF THIS VERDICT, not the
               arrow row's picked target. `measurable` and `justMated` cannot both
               hold: dockSituation() answers NoArm before it builds a read. */
            const char *whyTok = Vehicle::dockWhyToken(justMated ? Vehicle::DockSit::Go : s.why);
            const char *bTok = s.b ? s.b->displayName().c_str()
                                   : (justMated ? matedWith.c_str() : "");
            if(s.read.measurable) {
                /* turn= prints the FLIPPED figures, because that is what the dial
                   drew. push= and drift= cannot be flipped: tick.cpp applies the
                   flips only to the rotation keys, never the RCS channels. */
                printf("[dockwin] a=\"%s\" b=\"%s\" why=%s align=%.1f,%.1f"
                       " turn=%+.1f,%+.1f push=%+.2f,%+.2f drift=%+.2f,%+.2f"
                       " twist=%.2f rng=%.2f gap=%.2f cap=%.3f speed=%.2f"
                       " along=%.2f closing=%+.2f at=%.0f,%.0f size=%.0f,%.0f\n",
                       a->displayName().c_str(),
                       bTok,
                       whyTok,
                       acosUnit(s.read.axisCosA) * rad2deg,
                       acosUnit(s.read.axisCosB) * rad2deg,
                       d.turnYaw * rad2deg, d.turnPitch * rad2deg,
                       d.pushRight, d.pushUp, d.driftRight, d.driftUp,
                       twistDeg,
                       s.read.portRange, s.read.faceGap, s.read.captureRange,
                       s.read.relSpeed, s.read.along,
                       s.read.closing, wp.x, wp.y, wsz.x, wsz.y);
            } else {
                printf("[dockwin] a=\"%s\" b=\"%s\" why=%s at=%.0f,%.0f size=%.0f,%.0f\n",
                       a->displayName().c_str(), bTok, whyTok, wp.x, wp.y, wsz.x, wsz.y);
            }
        }
    });
}
/* The modal scrim: a full-viewport window drawn UNDER the card so a pending question
   cannot be clicked through (#234). It carries no widgets, but imgui hit-tests it.

   NOT flagged NoBringToFrontOnFocus: that flag makes CreateNewWindow push_front() the
   window (imgui.cpp:6791) -- the BACK of the display order. */
static void drawQuestionScrim() {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->Pos, ImGuiCond_Always);
    ImGui::SetNextWindowSize(vp->Size, ImGuiCond_Always);
    ImGui::Begin("##question_scrim", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize
               | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar
               | ImGuiWindowFlags_NoSavedSettings
               | ImGuiWindowFlags_NoBackground);
    ImGui::GetWindowDrawList()->AddRectFilled(
        vp->Pos, ImVec2(vp->Pos.x + vp->Size.x, vp->Pos.y + vp->Size.y),
        IM_COL32(0, 0, 0, 110));
    ImGui::End();
}

/* The question card (Game::ask). Deliberately NOT in the window table (uiwins.h): a
   card must show in every scene and must not vanish on TAB, and each of the table's
   gates is a way for a dialog to silently never draw. */
void drawQuestion(Game &g) {
    if(!g.question) { return; }
    drawQuestionScrim();
    static const ui::Options opts = []{
        ui::Options o;
        o.slot = ui::Slot::Center;
        o.fixed = true;              // no move, no resize; re-placed each frame
        o.fixed_width = 34.0f;       // font/DPI-relative; height fits content
        return o;
    }();

    int choice = -1;
    const bool drew = ui::Window("Question", opts, [&]{
        ImGui::TextWrapped("%s", g.question->text.c_str());
        ImGui::Spacing();
        const int n = (int)g.question->labels.size();
        if(n == 0) { return; }
        // Equal-width buttons across the card; fixed width keeps a long label from
        // overflowing its button.
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float bw = (ImGui::GetContentRegionAvail().x - gap * (n - 1)) / n;
        for(int i = 0; i < n; i++) {
            if(i > 0) { ImGui::SameLine(); }
            if(ImGui::Button(g.question->labels[i].c_str(), ImVec2(bw, 0.0f))) {
                choice = i;
            }
        }
    });
    assert(drew && "question pending but the card did not draw");
    /* Keep the card in front of the scrim: clicking the scrim focuses it, and FocusWindow
       moves the focused window to the display front. */
    if(ImGuiWindow *card = ImGui::FindWindowByName("Question")) {
        ImGui::BringWindowToDisplayFront(card);
    }
    // Answered after End(): answerQuestion destroys g.question, which the body above is
    // still reading.
    if(choice >= 0) { g.answerQuestion(choice); }
}

void drawToasts(Game &g) {
    /* A frame about to be screenshotted draws no toasts: they land dead centre and
       photograph the previous shot's message. The queue is untouched. */
    if(g.screenshot_requested) { return; }
    const double now = SDL_GetTicks() * 0.001;
    /* The kToastVisible newest toasts still alive, NEWEST FIRST: no container, because
       a fresh vector per frame cost 2.6 allocations while a toast was up (#964). The
       bound is the array's, not the queue cap (Game::toast keeps 2x for itself). */
    const ToastMsg *live[kToastVisible];
    int n = 0;
    for(auto it = g.toasts.rbegin(); it != g.toasts.rend() && n < kToastVisible; ++it) {
        if(now - it->born < kToastLife) { live[n++] = &*it; }
    }
    if(n == 0) { return; }

    const ImGuiViewport *vp = ImGui::GetMainViewport();
    const float cx = vp->WorkPos.x + vp->WorkSize.x * 0.5f;
    const float cy = vp->WorkPos.y + vp->WorkSize.y * 0.5f;

    ImGui::PushFont(g.bigger);
    const float line_h = ImGui::GetTextLineHeight();
    const float step = line_h * 1.3f;   // line height + a breath of spacing
    ImDrawList *dl = ImGui::GetForegroundDrawList();
    const float shadow = g.ui_scale;   // DPI-aware shadow offset
    for(int i = 0; i < n; i++) {
        const ToastMsg &t = *live[n - 1 - i];   // newest first in the array, oldest first here
        const double age = now - t.born;
        // Fade in over 0.25 s, fade out over the last 0.6 s of the life.
        const double a = std::min(1.0, std::min(age / 0.25,
                                                (kToastLife - age) / 0.6));
        const ImVec2 ts = ImGui::CalcTextSize(t.text.c_str());
        // Oldest on top, newest at the bottom.
        const float x = cx - ts.x * 0.5f;
        const float y = cy + (i - (n - 1) / 2.0f) * step - ts.y * 0.5f;
        // A soft shadow pass so the text reads over bright terrain too.
        dl->AddText(ImVec2(x + shadow, y + shadow),
                    IM_COL32(0, 0, 0, (int)(180.0 * a)), t.text.c_str());
        dl->AddText(ImVec2(x, y),
                    IM_COL32(255, 255, 255, (int)(255.0 * a)), t.text.c_str());
    }
    ImGui::PopFont();
}

/* Force overlay (F4): arrows for the forces the last simulated substep applied.
   Foreground draw list, no depth test. Anchoring: the recorded pos is the
   application point rel COM AT RECORD TIME, plus the ship's CURRENT COM, so the
   ship's travel between substep and paint cancels (Vehicle::ForceVec). Arrow
   length scales with camera distance; a bottom-left legend names only kinds on
   screen. */
static ImU32 forceKindColor(int kind) {
    switch(kind) {
        case Vehicle::kForceRcs:   return IM_COL32(80, 220, 255, 230);
        case Vehicle::kForceDrag:  return IM_COL32(110, 230, 110, 230);
        case Vehicle::kForceLift:  return IM_COL32(70, 210, 190, 230);
        case Vehicle::kForceChute: return IM_COL32(240, 230, 120, 230);
        case Vehicle::kForceCtrl:  return IM_COL32(200, 140, 255, 230);
        case Vehicle::kForceInduced: return IM_COL32(170, 150, 90, 230);
        /* Grey, not the drag family: the plate's own shape bill (#455) must not
           read as a paler shade of the hull's drag. */
        case Vehicle::kForceSurfDrag: return IM_COL32(190, 190, 190, 230);
        case Vehicle::kForceThrust: return IM_COL32(255, 165, 40, 235);
        case Vehicle::kForceGround: return IM_COL32(180, 120, 60, 235);
        /* Steel blue: the hull's own force, but it belongs to the hidden bodies and
           acts at theirs, so not a shade of the drag arrow (#947). */
        case Vehicle::kForceSide: return IM_COL32(110, 160, 230, 230);
        /* Paler twin of lift: same perpendicular-to-flow force, from the hull's own
           body, at the part that earned it (#1097). */
        case Vehicle::kForceBodyLift: return IM_COL32(150, 235, 210, 230);
        default:
            assert(!"unknown force overlay kind");
            return IM_COL32(255, 255, 255, 230);
    }
}
// The kind NAMES live on Vehicle (vehicle.h), because --force-log (tick.cpp) prints
// the same list as text: a name kept twice is a name that drifts between the legend
// a player reads and the log a bug gets filed from.
void drawForceOverlay(Game &g) {
    // Screenshots DO include the arrows: unlike toasts, the overlay is
    // explicitly opted into, and photographing it is the point.
    if(!g.show_force_overlay || g.ship == nullptr || g.camera == nullptr) { return; }
    const std::vector<Vehicle::ForceVec> &fvs = g.ship->lastForceVecs;
    if(fvs.empty()) { return; }
    double fmax = 0.0;
    for(const Vehicle::ForceVec &fv : fvs) { fmax = std::max(fmax, glm::length(fv.vec)); }
    // The COM is where the ship draws (it IS the render origin); cam.pos is
    // the unshifted eye position in the same space (the draw/view -renderOrigin
    // shifts cancel, pick.cpp).
    const glm::dvec3 com = g.ship->get_center_of_mass();
    const double camDist = glm::length(g.camera->pos - com);
    if(fmax <= 0.0 || camDist < 1e-3) { return; }
    const double lenW = camDist * 0.12;  // world length of the STRONGEST arrow
    ImDrawList *dl = ImGui::GetForegroundDrawList();
    // Single scale across kinds on purpose: a deployed chute SHOULD dwarf
    // the fins -- that ratio is the finding, not an artifact. Tiny forces
    // keep a readable stub + color below; only labels are culled.
    bool present[Vehicle::kForceKindCount] = {};
    for(const Vehicle::ForceVec &fv : fvs) {
        const double mag = glm::length(fv.vec);
        if(mag <= 0.0 || fv.kind < 0 || fv.kind >= Vehicle::kForceKindCount) {
            continue;
        }
        const glm::dvec3 dir = fv.vec / mag;
        const glm::dvec3 base = com + fv.pos;
        double ax, ay, bx, by;
        if(!projectPixel(g, base, ax, ay)) { continue; }
        if(!projectPixel(g, base + dir * (lenW * (mag / fmax)), bx, by)) { continue; }
        const ImU32 col = forceKindColor(fv.kind);
        const ImVec2 A((float)ax, (float)ay);
        ImVec2 B((float)bx, (float)by);
        float dx = B.x - A.x, dy = B.y - A.y;
        float len2 = sqrtf(dx * dx + dy * dy);
        if(len2 < 1e-3f) { continue; }  // force projects to a point here
        if(len2 < 14.0f) {
            // Minimum screen stub: a small force against a huge one (the
            // chute-vs-fins case) still shows its DIRECTION at any zoom.
            const float s = 14.0f / len2;
            dx *= s; dy *= s; len2 *= s;
            B = ImVec2(A.x + dx, A.y + dy);
        }
        present[fv.kind] = true;  // legend claims only kinds actually drawn
        dl->AddCircleFilled(A, 3.0f, col, 12);   // the application point
        dl->AddLine(A, B, col, 2.0f);
        if(len2 > 12.0f) {
            const ImVec2 d(dx / len2, dy / len2), p(-d.y, d.x);
            dl->AddTriangleFilled(
                B,
                ImVec2(B.x - d.x * 10.0f + p.x * 4.0f,
                       B.y - d.y * 10.0f + p.y * 4.0f),
                ImVec2(B.x - d.x * 10.0f - p.x * 4.0f,
                       B.y - d.y * 10.0f - p.y * 4.0f),
                col);
        }
        // Label the big forces only: a glider's wing trim otherwise stacks
        // dozens of numbers on the few pixels near their anchors.
        if(mag >= 0.08 * fmax) {
            char buf[48];
            int n = 0;
            /* #485: a surface's arrow carries the AoA THAT SURFACE read -- incidence,
               dihedral and rotation split a ship's surfaces by degrees, and a twin
               pair straddling the rotation axis differ in SIGN mid-swing (#453,
               #483). The number goes through drag.h::formatAlphaDeg; the dash branch
               is not reachable for these kinds today, but the flag is carried rather
               than assumed. Refused plates' arrows carry no angle fields at all. */
            if(fv.kind == Vehicle::kForceLift || fv.kind == Vehicle::kForceCtrl) {
                char ang[8];
                formatAlphaDeg(ang, sizeof ang, fv.alphaValid, (double)fv.alphaDeg);
                n = snprintf(buf, sizeof buf, "%.0f N a%s", mag, ang);
            } else {
                n = snprintf(buf, sizeof buf, "%.0f N", mag);
            }
            assert(n > 0 && n < (int)sizeof buf);
            dl->AddText(ImVec2(B.x + 6.0f, B.y - 6.0f), col, buf);
        }
    }
    // Legend: anchored just ABOVE the Orbital Map window where it is open
    // (its default home is the bottom-left slot), else the screen corner.
    // Shadowed text like the toasts, so it reads over bright terrain.
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    const float lineH = ImGui::GetTextLineHeight();
    float y = vp->WorkPos.y + vp->WorkSize.y - 8.0f - lineH;
    if(const ImGuiWindow *map = ImGui::FindWindowByName("Orbital Map")) {
        if(map->WasActive) { y = std::min(y, map->Pos.y - 6.0f - lineH); }
    }
    const float x = vp->WorkPos.x + 12.0f;
    for(int kind = 0; kind < Vehicle::kForceKindCount; kind++) {
        if(!present[kind]) { continue; }
        const ImU32 col = forceKindColor(kind);
        dl->AddLine(ImVec2(x, y + lineH * 0.5f), ImVec2(x + 18.0f, y + lineH * 0.5f),
                    col, 3.0f);
        dl->AddText(ImVec2(x + 25.0f, y + 1.0f), IM_COL32(0, 0, 0, 180),
                    Vehicle::forceKindName(kind));
        dl->AddText(ImVec2(x + 24.0f, y), col, Vehicle::forceKindName(kind));
        y -= lineH;
    }
}

/* The main menu: one shared shell for every scene. Items are fixed-width buttons: the
   window is AlwaysAutoResize and imgui measures from the PREVIOUS frame's content, so
   a hand-centered Text item feeds back into the measurement.
   `isRoot` scenes force the menu open every frame -- TAB, "Reset windows" or a stray
   SetOpen must not leave a scene with no UI. */
static void drawMenuWindow(Game &g, Win win, bool isRoot, const char *heading,
                           void (*nav)(Game &, float),
                           void (*navBottom)(Game &, float) = nullptr,
                           TerrainBody *backdrop = nullptr) {
    if(isRoot) { setWinOpen(win, true); }
    drawWin(g, win, [&] {
        bool &running = g.running;
        // One width for the whole column: the widest label (the title, in the bigger font)
        // plus frame padding.
        ImGui::PushFont(g.bigger);
        const float bw = ImMax(240.0f,
                               ImGui::CalcTextSize("Open Space Program").x
                               + ImGui::GetStyle().FramePadding.x * 2.0f);
        ImGui::PopFont();
        // Alpha-0 button colors: reads as plain text but keeps the button's stable layout.
        const ImVec4 invisible = ImVec4(0.0f, 0.0f, 0.0f, 0.0f);
        auto text_button = [&](const char *label) {
            ImGui::PushStyleColor(ImGuiCol_Button, invisible);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, invisible);
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, invisible);
            ImGui::Button(label, ImVec2(bw, 0.0f));
            ImGui::PopStyleColor(3);
        };
        ImGui::PushFont(g.bigger);
        text_button(heading);
        if(nav) { nav(g, bw); }
        if(ImGui::Button("Save/Load", ImVec2(bw, 0.0f))) {
            setWinOpen(W_SaveLoad, !winOpen(W_SaveLoad));
        }
        if(ImGui::Button("Settings", ImVec2(bw, 0.0f))) {
            setWinOpen(W_Settings, !winOpen(W_Settings));
        }
        if(ImGui::Button("Controls", ImVec2(bw, 0.0f))) {
            setWinOpen(W_Controls, !winOpen(W_Controls));
        }
        // The scene's exits (hub: "Return to title"), just above the app's own.
        if(navBottom) { navBottom(g, bw); }
        /* Quitting discards everything since the last manual save (no autosave, no
           save-on-quit), so a live game is asked first; the title screen keeps one click. */
        if(ImGui::Button("Quit game", ImVec2(bw, 0.0f))) {
            if(!gameRunning(g)) {
                running = false;
            } else {
                g.ask("Quit the game?\n\nEverything since your last save is lost.",
                      {"Quit", "Stay"},
                      [&g](int choice) {
                    if(choice == 0) { g.running = false; }
                });
            }
        }
        ImGui::PopFont();
        // The build's git version (src/version.h, `make version`), grayed as a footer.
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.55f, 0.55f, 1.0f));
        text_button(VERSION);
        /* #1300: WHICH world the backdrop is a picture OF -- the name of the BODY,
           not a readout of the camera's live angle. */
        if(backdrop != nullptr) {
            char where[128];
            const int wn = snprintf(where, sizeof where, "(%s)", backdrop->name.c_str());
            // A cut name would print a body that is not in the system at all. Names are short
            // today; a system file is player-authored, so the bound is asserted, not assumed.
            assert(wn > 0 && wn < (int)sizeof where);
            text_button(where);
        }
        ImGui::PopStyleColor();
    });
}

/* The per-scene nav blocks. Each closes its own menu before the transition it starts. */
static void navTitle(Game &g, float bw) {
    /* "last" = newest save by WRITE time, not newest game dir (save.h:latestSave).
       Cached as a path, never a pointer: the slot can be deleted between frames. */
    static const double kRescanSec = 1.0;
    static double nextRescan = 0.0;
    static std::string last;
    if(ImGui::GetTime() >= nextRescan) {
        nextRescan = ImGui::GetTime() + kRescanSec;
        last = latestSave(datadir::saves());
    }
    // Above "New Game": resuming beats starting over when there is a save.
    if(!last.empty() && ImGui::Button("Load last save", ImVec2(bw, 0.0f))) {
        const size_t slash = last.find('/');   // latestSave: "<game>/<slot>"
        const std::string gameLabel = gameDisplayName(last.substr(0, slash));
        const std::string slot = last.substr(slash + 1);
        /* Deferred: the load tears the fleet down immediately, and this window is
           Root -- later widgets this frame would read the new world under a click
           that has not finished drawing (#304). Slot captured, not re-looked-up. */
        const std::string dir = datadir::saves() + "/" + last;
        g.requestWorldOp([&g, dir, gameLabel, slot] {
            if(g.loadFrom(dir)) {
                g.toast("Loaded %s / %s", gameLabel.c_str(), slot.c_str());
            }
        });
    }
    // Opens the New Game setup sheet (system + difficulty), not an immediate start.
    if(ImGui::Button("New Game", ImVec2(bw, 0.0f))) {
        setWinOpen(W_NewGame, true);
    }
    if(ImGui::Button("Readme", ImVec2(bw, 0.0f))) {
        setWinOpen(W_Readme, !winOpen(W_Readme));
    }
}
static void navSpaceCenter(Game &g, float bw) {
    if(ImGui::Button("VAB", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        vabOpen(g);
    }
    // Open even with no ship yet (a new game before the first launch).
    if(ImGui::Button("Tracking Station", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        pushScene(g, SceneId::TrackingStation);
    }
    // The Research Lab: archive of recovered experiments, another excursion.
    if(ImGui::Button("Research Lab", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        pushScene(g, SceneId::ResearchLab);
    }
    // The Staff Lounge: the roster, and where everyone is, another excursion.
    if(ImGui::Button("Staff Lounge", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        pushScene(g, SceneId::StaffLounge);
    }
    // Offered only when the hub sits ON TOP of a live flight; when the hub IS the floor
    // there is nothing to pop to.
    if(g.ship != nullptr && ImGui::Button("Resume Flight", ImVec2(bw, 0.0f))) {
        setWinOpen(W_SpaceCenterMenu, false);
        popScene(g);
    }
    /* Shown whenever there is a ship to recover, including a walking crew member:
       one rule, not two (#316). */
    if(g.ship != nullptr
       && ImGui::Button("Recover Vessel", ImVec2(bw, 0.0f))) {
        g.recoverActive();
    }
    // "Return to title" lives in navSpaceCenterExit. Esc in the hub never exits to the
    // title -- it only pops to the flight (hubKeyActions).
    ImGui::Spacing();
}

/* The hub's bottom nav row: the exits. The confirm lives on the card, not on the
   button -- an armed first click overflowed the button. */
static void navSpaceCenterExit(Game &g, float bw) {
    if(ImGui::Button("Return to title", ImVec2(bw, 0.0f))) {
        g.ask("Return to the title screen?\n\nThe current flight is left behind.",
              {"Return", "Stay"},
              [&g](int choice) {
            if(choice != 0) { return; }
            setWinOpen(W_SpaceCenterMenu, false);
            /* The card answers inside drawQuestion, after this frame's paint -- so
               the teardown waits for the top of the next frame (#304). */
            g.requestWorldOp([&g] { g.resetToTitle(); });
        });
    }
}

// The two menus: one shell, one heading + nav block each, both Root. Each hands the shell the
// body its scene frames as a backdrop (#1300): the title picks one per system, the hub stands
// over home.
void drawTitleMenu(Game &g) {
    drawMenuWindow(g, W_TitleMenu, true, "Open Space Program", navTitle, nullptr, g.titleBody);
}

void drawSpaceCenterMenu(Game &g) {
    drawMenuWindow(g, W_SpaceCenterMenu, true, "Space Center", navSpaceCenter,
                   navSpaceCenterExit, g.home);
}

/* The hub's top bar: home calendar clock, science recovered, vessels out (free
   kerbals included). Read-only. */
void drawSpaceCenterTopBar(Game &g) {
    drawWin(g, W_SpaceCenterTopBar, [&] {
        const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
        char stamp[64];
        if(fmt_cal_time(cal, g.time, stamp, sizeof stamp)) {
            ImGui::TextUnformatted(stamp);
        } else {
            ImGui::Text("t=%.0f s", g.time);
        }
        ImGui::SameLine();
        ImGui::TextDisabled("|");
        ImGui::SameLine();
        ImGui::Text("Science: %d", g.science.score);
        ImGui::SameLine();
        ImGui::TextDisabled("|");
        ImGui::SameLine();
        ImGui::Text("Vessels: %d", (int)g.vehicles.size());
    });
}

// A save-slot name: whitelist to letters, digits, - _ . so it can never carry a
// path separator or be a dot-name. STRICTER than save.h's slugUsable on purpose
// (#269): the UI refuses bad names before the player types them into a filter.
static bool safeSlotName(const std::string &n) {
    if(n.empty() || n == "." || n == "..") { return false; }
    for(unsigned char c : n) {
        bool alnum = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                     (c >= '0' && c <= '9');
        if(!alnum && c != '-' && c != '_' && c != '.') { return false; }
    }
    return true;
}

// A game name is the tail of a game dir name under saves/ (<stamp>-<name>):
// save.h's gameNameUsable, which newGameDir now applies to itself as well (#269).

/* The New Game sheet's difficulty band. Narrower than the range --exhaust-scale
   and the save loader allow (0.5-5): past these the game stops being a game, and
   the CLI + hand-edited saves stay the door to the extremes. */
static constexpr float kExhaustUiMin = 0.8f;
static constexpr float kExhaustUiMax = 2.0f;
/* Hull-lift band, wider than the exhaust one: 0x IS the point (wings-only world,
   and the reason an opt-in can switch off without reverting its anchors). */
static constexpr float kHullLiftUiMin = 0.0f;
static constexpr float kHullLiftUiMax = 2.0f;

/* The New Game setup sheet: the game's name, which star system to load, and the
   exhaust-velocity scale (difficulty). The system list is a directory scan of
   res/systems, cached and re-read only when its mtime changes. */
void drawNewGame(Game &g) {
    // Selection + the scanned list persist across frames (and a close/reopen, so the last
    // pick sticks).
    static std::vector<std::string> systems;
    static bool scanned = false;
    static std::filesystem::file_time_type dirMtime;
    static int sysSel = 0;
    // The game's display name: the dir under saves/ it mints is <stamp>-<name>.
    static char nameBuf[256] = "game1";
    // The slider's draft value, committed to args.exhaust_scale only by Start: bound live,
    // it would survive Cancel / X and leak into settings.json via "Save settings".
    static float exhaustSel = 1.0f;
    // Same draft rule for the hull-lift scale: draft until Start.
    static float hullLiftSel = 1.0f;
    {
        std::error_code ec;
        const auto mtime = std::filesystem::last_write_time(
            resdir::path("res/systems"), ec);
        if(!ec && (!scanned || mtime != dirMtime)) {
            // Keep an in-progress pick across a rescan; only the FIRST scan seeds from the
            // running system (so Start is a no-op swap).
            const bool first = !scanned;
            std::string keep;
            if(!first && sysSel >= 0 && sysSel < (int)systems.size()) {
                keep = systems[(size_t)sysSel];
            }
            systems = list_systems(resdir::path("res/systems"));
            dirMtime = mtime;
            scanned = true;
            sysSel = 0;
            if(first) {
                const std::string &cur = g.systemPath.empty()
                                             ? g.args.system_file
                                             : g.systemPath;
                const size_t slash = cur.find_last_of('/');
                const std::string file =
                    (slash == std::string::npos) ? cur : cur.substr(slash + 1);
                keep = (file.size() > 5
                        && file.compare(file.size() - 5, 5, ".json") == 0)
                           ? file.substr(0, file.size() - 5)
                           : file;
            }
            for(size_t i = 0; i < systems.size(); i++) {
                if(systems[i] == keep) { sysSel = (int)i; break; }
            }
        }
    }
    if(sysSel >= (int)systems.size()) { sysSel = (int)systems.size() - 1; }
    if(sysSel < 0) { sysSel = 0; }

    drawWin(g, W_NewGame, [&] {
        // Re-seed the draft difficulty on every open, so Cancel / X discard the slider
        // edits. Clamped to the sheet's band: a --exhaust-scale 5 boot would
        // otherwise park the knob at 2.0 while Start committed 5.
        if(ImGui::IsWindowAppearing()) {
            exhaustSel = std::clamp(g.args.exhaust_scale, kExhaustUiMin, kExhaustUiMax);
            hullLiftSel = std::clamp(g.args.hull_lift_scale,
                                     kHullLiftUiMin, kHullLiftUiMax);
        }
        ImGui::TextWrapped(
            "Name the game, choose a star system, engine performance and how much "
            "the hull itself lifts, then start.");
        ImGui::Spacing();

        ImGui::Text("Game name");
        ImGui::SetNextItemWidth(220);
        ImGui::InputText("##newgame_name", nameBuf, sizeof(nameBuf));
        if(!gameNameUsable(nameBuf)) {
            ImGui::TextDisabled("(no / \\ : * ? \" < > | or control chars)");
        }
        ImGui::Spacing();

        ImGui::Text("System");
        ImGui::SetNextItemWidth(-1.0f);
        if(systems.empty()) {
            ImGui::TextDisabled("(none in res/systems)");
        } else if(uiBeginCombo("##newgame_system",
                                    systems[(size_t)sysSel].c_str())) {
            for(size_t i = 0; i < systems.size(); i++) {
                if(ImGui::Selectable(systems[i].c_str(), (int)i == sysSel)) {
                    sysSel = (int)i;
                }
            }
            ImGui::EndCombo();
        }

        ImGui::Spacing();
        ImGui::Text("Exhaust velocity scale (difficulty)");
        // Draft until Start (see exhaustSel above). Lower is harder (less thrust/delta-v).
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderFloat("##newgame_exhaust", &exhaustSel,
                           kExhaustUiMin, kExhaustUiMax, "%.2fx");
        ImGui::TextDisabled("0.8x harder  ·  1.0x stock  ·  2.0x easier");
        ImGui::TextDisabled("Stored in the save file.");

        ImGui::Spacing();
        ImGui::Text("Hull lift scale (difficulty)");
        /* The hull's own normal force -- what a wingless hull flies on. Draft until
           Start, like the row above. */
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderFloat("##newgame_hulllift", &hullLiftSel,
                           kHullLiftUiMin, kHullLiftUiMax, "%.2fx");
        ImGui::TextDisabled("0x wings only  ·  1x as authored  ·  2x hull-borne");
        ImGui::TextDisabled("Stored in the save file.");

        ImGui::Spacing();
        if(ImGui::Button("Start", ImVec2(120.0f, 0.0f))) {
            if(systems.empty()) {
                g.toast("No systems in res/systems");
            } else if(!gameNameUsable(nameBuf)) {
                g.toast("Give the game a name (spaces are fine)");
            } else {
                const std::string path =
                    "res/systems/" + systems[(size_t)sysSel] + ".json";
                /* Deferred (#304): startNewGame tears the world down. The sheet's
                   statics still EXIST when this runs but hold whatever the next
                   frame's draw left in them -- copy the name and scales out. */
                const std::string gameName = nameBuf;
                const float exhaust = exhaustSel;   // static: copy, do not capture
                const float hullLift = hullLiftSel; // ... same reason, same window
                g.requestWorldOp([&g, gameName, path, exhaust, hullLift] {
                    if(g.startNewGame(gameName, path, exhaust, hullLift)) {
                        setWinOpen(W_NewGame, false);
                    }
                });
            }
        }
        ImGui::SameLine();
        if(ImGui::Button("Cancel", ImVec2(120.0f, 0.0f))) {
            setWinOpen(W_NewGame, false);
        }
    });
}

/* The Flight Summary (W_FlightSummary), opened by the hub's "Recover Vessel": the
   recovered vessel, the flight duration, and the SoI enter/leave journal. Transient;
   Space-Center-only. */
void drawFlightSummary(Game &g) {
    drawWin(g, W_FlightSummary, [&] {
        const Game::FlightSummary &fs = g.flightSummary;
        ImGui::PushFont(g.bigger);
        ImGui::TextUnformatted("Flight complete!");
        ImGui::PopFont();
        ImGui::Spacing();
        ImGui::TextWrapped(
            "Congratulations — a successful flight. "
            "The vessel and its crew are home.");
        ImGui::Spacing();
        ImGui::Text("Vessel: %s", fs.shipName.c_str());
        const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
        const double dt = fs.end_t - fs.log.start_t;
        char dur[32];
        fmt_cal_duration(cal, dt, dur, sizeof dur);
        ImGui::Text("Duration: %s", dur);
        char stamp[64];
        if(fmt_cal_time(cal, fs.log.start_t, stamp, sizeof stamp)) {
            ImGui::Text("Started:  %s", stamp);
            if(g.sys.home) {
                ImGui::SameLine();
                ImGui::TextDisabled("(%s)", g.sys.home->name.c_str());
            }
        }
        if(fmt_cal_time(cal, fs.end_t, stamp, sizeof stamp)) {
            ImGui::Text("Recovered: %s", stamp);
        }
        if(fs.scienceGained > 0) {
            ImGui::Spacing();
            ImGui::Text("Science: +%d", fs.scienceGained);
            if(!fs.newExperiments.empty()) {
                ImGui::Indent();
                for(const Experiment &e : fs.newExperiments) {
                    ImGui::Text("new:   %s%s", experimentName(e).c_str(),
                                measured(e).c_str());
                }
                ImGui::Unindent();
            }
            if(fs.repeatScience > 0) {
                // Re-farmed experiments: scored down by diminishing returns.
                ImGui::TextDisabled("%d from repeats (already recovered)",
                                    fs.repeatScience);
            }
            ImGui::Text("Total science: %d", g.science.score);
        }
        ImGui::Spacing();
        if(fs.log.events.empty()) {
            ImGui::TextDisabled("No recorded events.");
        } else {
            ImGui::TextUnformatted("Events");
            ImGui::Indent();
            for(const FlightEvent &e : fs.log.events) {
                char ts[48];
                if(!fmt_cal_compact(cal, e.t, ts, sizeof ts)) {
                    snprintf(ts, sizeof ts, "t=%.0f", e.t);
                }
                ImGui::Text("%s  %s %s", ts,
                            e.enter ? "entered" : "left", e.body.c_str());
            }
            ImGui::Unindent();
        }
        ImGui::Spacing();
        if(ImGui::Button("OK", ImVec2(120.0f, 0.0f))) {
            setWinOpen(W_FlightSummary, false);
        }
    });
}

/* The title screen's README panel: the readme as plain text (no markdown renderer, so
   HTML image tags drop and heading / bold markers strip). First readable candidate wins. */
static const std::vector<std::string> &readmeLines() {
    static const std::vector<std::string> lines = [] {
        namespace fs = std::filesystem;
        const std::string root = resdir::root();
        const std::string cands[] = {
            root + "release/README.md",
            root + "README.md",
            root + "../doc/README.md",
        };
        std::string text;
        for(const std::string &p : cands) {
            std::ifstream f(p);
            if(!f) { continue; }
            std::ostringstream ss;
            ss << f.rdbuf();
            if(!ss.str().empty()) {
                text = ss.str();
                break;
            }
        }
        if(text.empty()) { text = "(README.md not found)\n"; }

        std::vector<std::string> out;
        std::istringstream in(text);
        std::string line;
        while(std::getline(in, line)) {
            if(!line.empty() && line.back() == '\r') { line.pop_back(); }
            // HTML image tags are not renderable here; drop the line.
            if(line.compare(0, 4, "<img") == 0) { continue; }
            size_t i = 0;
            while(i < line.size() && line[i] == '#') { i++; }
            if(i > 0 && i < line.size() && line[i] == ' ') {
                line.erase(0, i + 1);
            }
            for(size_t b; (b = line.find("**")) != std::string::npos; ) {
                line.erase(b, 2);
            }
            out.push_back(line);
        }
        return out;
    }();
    return lines;
}

void drawReadme(Game &g) {
    drawWin(g, W_Readme, [&] {
        // Scroll box: the readme is longer than a fitted panel.
        ImGui::BeginChild("readme_body", ImVec2(0.0f, 0.0f));
        for(const std::string &line : readmeLines()) {
            if(line.empty()) {
                ImGui::Spacing();
            } else {
                ImGui::TextWrapped("%s", line.c_str());
            }
        }
        ImGui::EndChild();
    });
}

/* Case-insensitive matching for the Save/Load filter. Explicit ASCII, not
   std::tolower: the locale would make a typed needle disagree with the name on
   disk for anything outside ASCII. */
static std::string lowerCase(const std::string &s) {
    std::string out = s;
    for(char &c : out) {
        if(c >= 'A' && c <= 'Z') { c = (char)(c - 'A' + 'a'); }
    }
    return out;
}

/* Re-derive this frame's row from a NAME (#78): both columns are directory scans
   that re-sort under the open window, so an index-selection survives only by luck
   -- and the luck is a Load or Delete aimed at a save nobody picked. EMPTY key =
   nothing picked yet -> top row (quickload-by-Enter depends on it); a key not in
   the list this frame answers -1, which every button gates on. */
static int resolveSelection(const std::vector<std::string> &names, const std::string &key) {
    if(key.empty()) { return names.empty() ? -1 : 0; }
    for(size_t i = 0; i < names.size(); i++) {
        if(names[i] == key) { return (int)i; }
    }
    return -1;
}

/* A game dir's identity: the same display name can exist under two roots (the player's
   saves/ and a Game Debug fixture root) and hand-named dirs carry no stamp, so the key is
   root + dirName, not the label the row shows. */
static std::string gameKeyOf(const GameEntry &e) { return e.root + "/" + e.dirName; }

static int resolveGame(const std::vector<GameEntry> &games, const std::string &key) {
    if(key.empty()) { return games.empty() ? -1 : 0; }
    for(size_t i = 0; i < games.size(); i++) {
        if(gameKeyOf(games[i]) == key) { return (int)i; }
    }
    return -1;
}

void drawSaveLoad(Game &g) {
    // The slot name and the selections persist (static): so the player does not retype,
    // and Load/Delete act on the chosen row.
    static char nameBuf[256] = "save1";
    static char filterBuf[128] = "";
    static std::string gameKey;      // gameKeyOf() of the picked game
    static std::string slotKey;      // the picked slot's dir name
    static std::string prevGameKey;  // a game switch drops the slot selection
    /* Both lists are directory scans: refresh at ~1 Hz while the window is open. A save
       or delete resets the timer, so your own action shows on the next frame. */
    static const double kRescanSec = 1.0;
    static double nextRescan = 0.0;
    static std::vector<GameEntry> games;
    static std::vector<std::string> slots;

    drawWin(g, W_SaveLoad, [&] {
        const bool due = ImGui::GetTime() >= nextRescan;
        if(due) {
            nextRescan = ImGui::GetTime() + kRescanSec;
            // The player's saves/ always first, then the Game Debug additions.
            std::vector<std::string> roots{datadir::saves()};
            roots.insert(roots.end(), g.extra_save_roots.begin(),
                         g.extra_save_roots.end());
            games = list_games(roots);
        }
        /* Both selections resolved from their key every frame, not carried as an
           index: a re-scan re-sorts, and a clamp is how a wrong row gets loaded
           (#78). */
        const int gameSel = resolveGame(games, gameKey);
        const bool gameChanged = (gameKey != prevGameKey);
        if(gameChanged) {
            slotKey.clear();          // a game switch drops to the new game's top slot
            prevGameKey = gameKey;
        }
        if(gameSel >= 0 && (due || gameChanged)) {
            slots = list_saves(games[gameSel].root + "/" + games[gameSel].dirName);
        } else if(gameSel < 0 && !slots.empty()) {
            slots.clear();            // the picked game is gone: no slot column to show
        }
        const int slotSel = resolveSelection(slots, slotKey);

        // --- save-as: capture the live ships + crew + clock ----------------
        ImGui::TextWrapped(
            "Save the current game (%s) -- its ships, crew and clock -- "
            "into a slot of it.", g.gameName.c_str());
        ImGui::SetNextItemWidth(220);
        ImGui::InputText("##newslot", nameBuf, sizeof(nameBuf));
        ImGui::SameLine();
        // quicksave-NN is the F5 pool: a hand-saved slot under that name would join the
        // rotation and a wrap could clobber it.
        const bool nameOk = safeSlotName(nameBuf) && quicksaveNN(nameBuf) < 0;
        if(ImGui::Button("Save##saveload") && nameOk) {
            const std::string gamedir = g.ensureGameDir();
            if(gamedir.empty()) {
                g.toast("Save failed: no game directory");
            } else {
                const std::string dir = gamedir + "/" + nameBuf;
                try {
                    save_game(g, dir);
                    g.toast("Saved to %s/%s", g.gameName.c_str(), nameBuf);
                    nextRescan = 0.0;   // the new slot joins the list next frame
                } catch(const std::exception &e) {
                    g.toast("Save failed: %s", e.what());
                }
            }
        }
        if(!nameOk) {
            ImGui::SameLine();
            if(!safeSlotName(nameBuf)) {
                ImGui::TextDisabled("(name: letters, digits, - _ . only)");
            } else {
                ImGui::TextDisabled("(quicksave-NN is reserved for F5)");
            }
        }

        ImGui::Separator();

        // --- load / delete an existing game's slot --------------------------
        ImGui::Text("Existing games and their saves:");
        if(games.empty()) {
            ImGui::TextDisabled("(none yet)");
        } else {
            /* The slot column can hold 50 fixture saves or a 100-deep quicksave pool
               and imgui draws only what fits, so the filter narrows the column
               instead of scrolling it. `shown` holds INDICES INTO `slots`: the rows
               are a view, the selection is not. The games column is not filtered --
               it is short. */
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            ImGui::InputText("##filter", filterBuf, sizeof filterBuf);
            const std::string needle = lowerCase(filterBuf);
            std::vector<int> shown;
            for(size_t i = 0; i < slots.size(); i++) {
                if(needle.empty()
                   || lowerCase(slots[i]).find(needle) != std::string::npos) {
                    shown.push_back((int)i);
                }
            }
            /* A filter that hides the selected row does NOT move the selection:
               parking it on the first match would let Load fire on a save nobody
               picked. The buttons gate on the selection being one of the rows on
               screen instead. */
            const bool selShown =
                std::find(shown.begin(), shown.end(), slotSel) != shown.end();

            // Two half-width columns (games | slots of the selected game).
            const float full = ImGui::GetContentRegionAvail().x;
            const float w = (full - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
            ImGui::BeginChild("##games", ImVec2(w, 180.0f));
            for(size_t i = 0; i < games.size(); i++) {
                if(ImGui::Selectable(games[i].name.c_str(), (int)i == gameSel)) {
                    gameKey = gameKeyOf(games[i]);
                }
            }
            ImGui::EndChild();
            ImGui::SameLine();
            ImGui::BeginChild("##slots", ImVec2(w, 180.0f));
            if(slots.empty()) {
                ImGui::TextDisabled("(no saves in this game)");
            } else if(shown.empty()) {
                ImGui::TextDisabled("(none match \"%s\")", filterBuf);
            }
            for(int i : shown) {
                if(ImGui::Selectable(slots[i].c_str(), i == slotSel)) {
                    slotKey = slots[i];
                }
            }
            ImGui::EndChild();
            ImGui::Spacing();
            if(ImGui::Button("Load##saveload") && gameSel >= 0 && slotSel >= 0
               && selShown) {
                const std::string dir = games[gameSel].root + "/" +
                                      games[gameSel].dirName + "/" + slots[slotSel];
                const std::string gameName = games[gameSel].name;
                const std::string slotName = slots[slotSel];
                /* Deferred to the top of the next frame (#304): the load deletes
                   the fleet immediately, and this sheet is drawn last only by
                   convention. loadFrom adopts the game's identity. */
                g.requestWorldOp([&g, dir, gameName, slotName] {
                    if(g.loadFrom(dir)) {
                        g.toast("Loaded %s/%s", gameName.c_str(), slotName.c_str());
                        setWinOpen(W_SaveLoad, false);
                        // The sheet reopens on the list the player expects to
                        // see, not still narrowed to the save just loaded.
                        filterBuf[0] = '\0';
                    }
                });
            }
            ImGui::SameLine();
            /* Only the player's own saves/ is deletable: the fixture rows are
               git-tracked files other cases load, and one stray click would
               destroy a fixture nobody can put back by playing. */
            const bool deletable = gameSel >= 0
                                && games[gameSel].root == datadir::saves();
            if(!deletable) { ImGui::BeginDisabled(); }
            if(ImGui::Button("Delete##saveload") && gameSel >= 0 && slotSel >= 0
               && selShown && deletable) {
                const std::string root = games[gameSel].root;
                const std::string dir = root + "/" +
                                      games[gameSel].dirName + "/" + slots[slotSel];
                try {
                    delete_save(dir, root);
                    g.toast("Deleted %s/%s", games[gameSel].name.c_str(),
                            slots[slotSel].c_str());
                    slotKey.clear();  // the slot list shrank under the selection: fall
                                      // back to the top row rather than to whatever slot
                                      // slid into the dead index
                    nextRescan = 0.0;   // and the deleted row goes away next frame
                } catch(const std::exception &e) {
                    g.toast("Delete failed: %s", e.what());
                }
            }
            if(!deletable) {
                ImGui::EndDisabled();
                ImGui::SameLine();
                ImGui::TextDisabled("(not a saves/ dir)");
            }
            ImGui::SameLine();
            /* A refused load leaves the sheet open so another slot can be tried,
               but then it sits over the menu that would close it. */
            if(ImGui::Button("Close##saveload")) {
                setWinOpen(W_SaveLoad, false);
            }
        }
    });
}

/* The VAB part window: right-click a part in the 3D view (vabPickPart,
   events.cpp) and it says what that part IS. Choosing a seat in a capsule is
   what makes a launch fill NAMED seats instead of FIFO (VabState::seatAssigns).
   Read-only because the build tree carries no resource state and Vehicle::init
   tops every tank up at build: these are the numbers the ship launches with.
   Plain Begin/End placed once per open (#324: there is only one at a time, and
   opening resets partWinPlaced). Seat dropdowns go through uiBeginCombo so the
   suite can drive them (#251); --ui-focus aims the click (#311). */
void drawVabPartWindow(Game &g) {
    if(g.vab.partWinId.empty()) { return; }
    /* Not const: the placement buttons (#1047) write this part. Holding a pointer
       into g.vab.build.parts is safe for ONE reason -- this lookup runs every
       frame after the ops that swap that vector (detach/Delete live in the VAB
       panel above, vabPlace runs after the whole UI pass). Anything added here
       that mutates the vector from inside this window would dangle: re-derive
       from partWinId, never cache an index. */
    BuildPart *bp = nullptr;
    int bpIndex = -1;   // the same part by index, for the ops that take one (vabFlipPart)
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        if(g.vab.build.parts[i].id == g.vab.partWinId) {
            bp = &g.vab.build.parts[i];
            bpIndex = (int)i;
            break;
        }
    }
    if(bp == nullptr || bp->def == nullptr) {
        g.vab.partWinId.clear();   // the part was deleted or detached
        return;
    }
    const PartDef &def = *bp->def;

    /* The title is the catalog label with the build id as the hidden ## suffix,
       so two capsules of the same def are two windows and --ui-click names the
       one it means. */
    char name[256];
    snprintf(name, sizeof(name), "%s##%s", def.label().c_str(), bp->id.c_str());
    if(!g.vab.partWinPlaced) {
        /* Near the click, flipping sides when there is no room (as drawPartWindows).
           The size is an ESTIMATE -- imgui has not auto-fitted yet -- and the clamp
           after Begin is what keeps the card on screen. */
        const ImGuiViewport *vp = ImGui::GetMainViewport();
        const float maxw = 320.0f, maxh = 420.0f, gap = 12.0f;
        float x = (float)g.vab.partWinMx + gap;
        float y = (float)g.vab.partWinMy + gap;
        if(x + maxw > vp->WorkPos.x + vp->WorkSize.x) {
            x = (float)g.vab.partWinMx - gap - maxw;
        }
        if(y + maxh > vp->WorkPos.y + vp->WorkSize.y) {
            y = (float)g.vab.partWinMy - gap - maxh;
        }
        x = std::max(x, (float)vp->WorkPos.x);
        y = std::max(y, (float)vp->WorkPos.y);
        ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Appearing);
        g.vab.partWinPlaced = true;
    }

    StaticBuilding *pad = homeCrewPad(g.sys);
    bool open = true;
    if(ImGui::Begin(name, &open, ImGuiWindowFlags_NoSavedSettings)) {
        /* Keep the card inside the work area, every frame: placement cannot know
           the width (the window auto-fits its widest Text row), and imgui's
           auto-fit clamp bounds SIZE, not position. A row outside the viewport
           stops existing for --ui-click, which clips. GetWindowSize is last
           frame's. */
        const ImGuiViewport *vp = ImGui::GetMainViewport();
        const ImVec2 pos = ImGui::GetWindowPos();
        const ImVec2 size = ImGui::GetWindowSize();
        float hx = vp->WorkPos.x + vp->WorkSize.x - size.x;
        float hy = vp->WorkPos.y + vp->WorkSize.y - size.y;
        if(hx < vp->WorkPos.x) { hx = vp->WorkPos.x; }   // wider than the screen
        if(hy < vp->WorkPos.y) { hy = vp->WorkPos.y; }
        if(pos.x < vp->WorkPos.x || pos.y < vp->WorkPos.y
           || pos.x > hx || pos.y > hy) {
            ImGui::SetWindowPos(ImVec2(std::min(std::max(pos.x, vp->WorkPos.x), hx),
                                       std::min(std::max(pos.y, vp->WorkPos.y), hy)));
        }
        ImGui::Text("%s (%s)", def.label().c_str(), bp->id.c_str());
        if(!def.type.empty()) { uiText("Type: %s", def.type.c_str()); }
        /* def->mass is DRY (staging.h); the second number is everything the tanks
           hold at launch (Vehicle::init tops them up), incl. inert load.
           partLoadMass is the same sum the loaders price, so this window cannot
           drift from what the ship weighs at the pad. */
        const double carried = partLoadMass(def) - def.mass;
        uiText("Mass: %.3fkg + %.3fkg at launch", def.mass, carried);
        drawPartPhysique(def);
        for(int r = 0; r < (int)ResourceType::Num; r++) {
            if(def.capacity[r] <= 0.0) { continue; }
            uiText("Carries %.1f%s %s", def.capacity[r],
                   resourceUnit((ResourceType)r), resourceLabel((ResourceType)r));
        }
        if(def.crew_capacity > 0) {
            ImGui::Separator();
            uiText("%d staff at the launch pad",
                   pad != nullptr ? (int)pad->crew.size() : 0);
        }
        // A part with no seats runs none of this loop.
        for(int slot = 0; slot < def.crew_capacity; slot++) {
            uint64_t cur = 0;
            for(const VabState::SeatAssign &a : g.vab.seatAssigns) {
                if(a.partId == bp->id && a.slot == slot) { cur = a.profileId; }
            }
            const KerbalProfile *cp = cur != 0 ? g.roster.find(cur) : nullptr;
            char preview[128];
            snprintf(preview, sizeof(preview), "%s",
                     cp != nullptr ? cp->name.c_str() : "Empty");
            char lbl[64];
            snprintf(lbl, sizeof(lbl), "Seat %d##s%d", slot + 1, slot);
            ImGui::SetNextItemWidth(-1.0f);
            if(uiBeginCombo(lbl, preview)) {
                /* The shade dot needs a gutter of its own: a combo popup sizes to
                   its WIDEST row, so a dot on the row's right edge lands on that
                   row's last glyph. Widening the left padding moves the text, not
                   the label --ui-click addresses (#326). */
                const float dotr = ImGui::GetFontSize() * 0.28f;
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                                    ImVec2(dotr * 2.6f,
                                           ImGui::GetStyle().FramePadding.y));
                if(ImGui::Selectable("Empty", cur == 0)) {
                    vabAssignSeat(g, bp->id, slot, 0);
                }
                if(pad != nullptr) {
                    for(const Part *suit : pad->crew) {
                        /* Every pad suit wears a roster entry (crew.h), so its id
                           is always a legal key. id 0 belongs to "Empty" -- a
                           plan marker, not a person (#394). */
                        assert(suit->kerbal != nullptr && suit->kerbal->id != 0);
                        const KerbalProfile &kp = *suit->kerbal;
                        /* Already in another seat of THIS build: naming one person
                           twice makes the launch refuse, so grey it out. */
                        bool seated = false;
                        for(const VabState::SeatAssign &a : g.vab.seatAssigns) {
                            if(a.profileId == kp.id
                               && !(a.partId == bp->id && a.slot == slot)) {
                                seated = true;
                                break;
                            }
                        }
                        char item[160];
                        snprintf(item, sizeof(item), "%s%s", kp.name.c_str(),
                                 seated ? "  (seated)" : "");
                        if(seated) { ImGui::BeginDisabled(); }
                        if(ImGui::Selectable(item, kp.id == cur)) {
                            vabAssignSeat(g, bp->id, slot, kp.id);
                        }
                        if(seated) { ImGui::EndDisabled(); }
                        /* Drawn after Selectable, whose rect it needs: the dot sits
                           in the gutter the FramePadding push bought. */
                        const ImVec2 lo = ImGui::GetItemRectMin();
                        const ImVec2 hi = ImGui::GetItemRectMax();
                        shadeDot(ImGui::GetWindowDrawList(),
                                 ImVec2(lo.x + dotr, (lo.y + hi.y) * 0.5f),
                                 dotr, kp.complexion());
                    }
                }
                ImGui::PopStyleVar();   // the dot's FramePadding gutter
                ImGui::EndCombo();
            }
        }
        /* #1047: placement. "gap" is the authored "offset" along the attach axis;
           the shift is metres in the PARENT's frame (ShipPart::shift: its Z is the
           parent's stack axis, not the contact normal). Both land in the SOLVED
           pose, so a child's row moves by the same amount as its parent's.
           0.05 m a click, 0.5 m with Shift. The gap clamps at 0: the loader refuses
           a negative "offset". Rows print AFTER the buttons so on the click frame
           they describe the same pose, and go through uiText (#601). */
        if(bp->parent >= 0) {
            ImGui::Separator();
            /* The parent always precedes its child in construction order
               (recomputePoses asserts it), so indexing here is safe. */
            const BuildPart &par = g.vab.build.parts[(size_t)bp->parent];
            const double pstep = (ImGui::GetIO().KeyMods & ImGuiMod_Shift) ? 0.5 : 0.05;
            bool moved = false;
            if(ImGui::Button("gap-##pos")) { bp->offset = std::max(0.0, bp->offset - pstep); moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("gap+##pos")) { bp->offset += pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("x-##pos")) { bp->shift.x -= pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("x+##pos")) { bp->shift.x += pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("y-##pos")) { bp->shift.y -= pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("y+##pos")) { bp->shift.y += pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("z-##pos")) { bp->shift.z -= pstep; moved = true; }
            ImGui::SameLine();
            if(ImGui::Button("z+##pos")) { bp->shift.z += pstep; moved = true; }
            ImGui::SameLine();
            /* #1151: WHICH of this part's stack ends mates the parent's node -- a
               docking port onto a docking port wants the far end, nose to nose.
               A surface edge has no ends, so the button is registered but greyed
               (#601: the reason has to be visible to --ui-list). */
            if(bp->attach == AttachMode::Surface) {
                ImGui::BeginDisabled();
                ImGui::Button("flip##pos");
                ImGui::EndDisabled();
            } else if(ImGui::Button("flip##pos")) {
                vabFlipPart(g, bpIndex);
            }
            ImGui::SameLine();
            if(ImGui::Button("reset##pos")) {
                /* Back to what the DESIGN said, not to zero: "gap" is authored and
                   the editor has no undo. The baseline rides on the BuildPart, so
                   it survives re-picking the part. */
                if(bp->offset != bp->authoredOffset || bp->shift != bp->authoredShift) {
                    bp->offset = bp->authoredOffset;
                    bp->shift = bp->authoredShift;
                    moved = true;
                }
            }
            if(moved) {
                g.vab.build.recomputePoses();
                /* fflush: under the harness stdout is block-buffered and a case
                   tying this to a --ui-list dump needs order. The parent's ID goes
                   in because these are the parent's axes. */
                printf("[vab] placement %s in %s: gap %.2f m shift %+.2f %+.2f %+.2f m\n",
                       bp->id.c_str(), par.id.c_str(),
                       bp->offset, bp->shift.x, bp->shift.y, bp->shift.z);
                fflush(stdout);
            }
            /* After the buttons: a click both requests and solves in one frame, so
               printing the request first would show yesterday's request next to
               today's pose. */
            uiText("in %s: gap %.2f m  shift %+.2f %+.2f %+.2f m  step %.2f",
                   par.def != nullptr ? par.def->label().c_str() : par.id.c_str(),
                   bp->offset, bp->shift.x, bp->shift.y, bp->shift.z, pstep);
            uiText("on the ship: %+.2f %+.2f %+.2f m",
                   bp->localPos.x, bp->localPos.y, bp->localPos.z);
            /* The edge itself, in the ids the ship file will carry: top<->top turns
               this part end over end so the free ends face each other (#1151). */
            if(bp->attach != AttachMode::Surface) {
                uiText("edge: %s on %s <-> %s on this part",
                       bp->parentNode.c_str(), par.id.c_str(), bp->childNode.c_str());
            } else {
                uiTextDisabled("edge: surface -- no stack ends to choose");
            }
            /* #1151: what the half that LEAVES this seam is called ("undock_as" in
               the ship file). Only port-on-port can become a seam, so the field
               appears there and not on every part. */
            if(bp->def != nullptr && par.def != nullptr
               && bp->def->docking_port && par.def->docking_port) {
                if(g.vab.nameEditId != bp->id) {
                    g.vab.nameEditId = bp->id;
                    snprintf(g.vab.nameEdit, sizeof g.vab.nameEdit, "%s",
                             bp->undockAs.c_str());
                }
                if(ImGui::InputText("name the hull that leaves##pos", g.vab.nameEdit,
                                    sizeof g.vab.nameEdit)) {
                    bp->undockAs = g.vab.nameEdit;
                    printf("[vab] name the hull leaving '%s' as \"%s\"\n",
                           bp->id.c_str(), bp->undockAs.c_str());
                    fflush(stdout);
                }
                if(bp->undockAs.empty()) {
                    /* The fallback spelled out instead of waiting to surprise the
                       player in a toast. */
                    uiTextDisabled("blank leaves it as \"%s %s\"",
                                   g.vab.build.name.c_str(), bp->id.c_str());
                }
            }
        } else {
            /* Registered like the rows, not a plain imgui line: "why is there no
               placement block" is a fact a case can read (#601). */
            ImGui::Separator();
            uiTextDisabled("placement: root -- the ship frame is built on it");
        }
    }
    ImGui::End();
    if(!open) { g.vab.partWinId.clear(); }
}

/* One place invalidates the Staging cache (#293): the rows and the overlay's
   id->index map share one signature key, so they cannot disagree. The signature
   is passed in rather than computed: O(parts), memoised once per frame. */
static void ensureStagingCache(Game &g, uint64_t sig, double gLaunch) {
    if(g.vab.stagingSig == sig) { return; }
    g.vab.stagingSig = sig;
    g.vab.stagingRows = computeStaging(g.vab.build, gLaunch, g.args.exhaust_scale);
    /* Rows and groups describe the same build or neither does. (#1022 dropped
       validateStaging's verdicts from this key; the checker runs where read.) */
    g.vab.stagingGroups = stagingLabels(g.vab.build);
    g.vab.partIndex.clear();
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        // Last match wins, matching the overlay's old whole-vector scan. Part ids
        // are unique (nextBuildId, graftTree uniquifies), so this is form.
        g.vab.partIndex[g.vab.build.parts[i].id] = (int)i;
    }
}

void drawVabUI(Game &g) {
    /* Clear the ladder's hover tint above every gate: nothing in the ladder clears
       it once the window is gone, and it would strand on an index of a build that
       may change under it. */
    if(!g.ui_visible || !winOpen(W_Staging)) { g.vab.listHover = -1; }
    /* TAB: the two panels below are raw Begin calls, not in the window table, so
       this is their only gate. */
    if(!g.ui_visible) { return; }

    int hoveredLink = -1;   // the fuel-link list row under the mouse (overlay reads it)

    /* Free-port gizmos: a green dot at every unconsumed stack node, projected to window
       pixels (projectPixel). Drawn on the foreground layer so the far-side ports stay
       discoverable. */
    if(g.camera != nullptr) {
        ImDrawList *dl = ImGui::GetForegroundDrawList();
        /* One pass over parts covers every port: asking port by port was parts x
           nodes x parts and the largest per-frame cost in the VAB (#542). */
        g.vab.build.fillNodeTaken(g.vab.buildNodeTaken);
        for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
            const BuildPart &bp = g.vab.build.parts[i];
            if(bp.def == nullptr) { continue; }
            for(size_t k = 0; k < bp.def->nodes.size(); k++) {
                const Node &n = bp.def->nodes[k];
                if(n.surface) { continue; }
                if(g.vab.buildNodeTaken[i] & (1ull << k)) { continue; }
                double px = 0, py = 0;
                if(!projectPixel(g, vabNodePos(g, (int)i, (int)k), px, py)) { continue; }
                const ImVec2 c((float)px, (float)py);
                dl->AddCircleFilled(c, 4.0f, IM_COL32(90, 230, 140, 210));
                dl->AddCircle(c, 4.0f, IM_COL32(15, 60, 30, 255), 0, 1.5f);
            }
        }
    }

    // g.vab.saveName holds a NAME, not a path. The load picker: stock res/ships,
    // the player's ships/, plus the dev tree under Game Debug. The roster is a set
    // of names, so which tree a row opens is shipDefFile's call. Cached, re-read
    // on mtime change or a flip.
    static std::vector<std::string> vehicleNames;
    static bool vehiclesScanned = false;   // a real mtime could be the epoch; don't rely on that
    static bool vehiclesScannedDev = false;  // the roster depends on the switch
    static std::vector<std::filesystem::file_time_type> rootMtime;
    {
        std::vector<std::string> roots{resdir::path("res/ships"),
                                       datadir::ships()};
        if(g.dev_vehicles) { roots.push_back(kFixtureVehicleRoot); }
        std::error_code ec;
        std::vector<std::filesystem::file_time_type> now;
        for(const std::string &r : roots) {
            const auto mt = std::filesystem::last_write_time(r, ec);
            now.push_back(ec ? std::filesystem::file_time_type{} : mt);
        }
        if(!vehiclesScanned || now != rootMtime
           || vehiclesScannedDev != g.dev_vehicles) {
            vehicleNames.clear();
            for(const std::string &r : roots) {
                for(const std::string &s : list_vab_vehicle_defs(r, g.dev_vehicles)) {
                    if(std::find(vehicleNames.begin(), vehicleNames.end(), s)
                       == vehicleNames.end()) {
                        vehicleNames.push_back(s);
                    }
                }
            }
            std::sort(vehicleNames.begin(), vehicleNames.end());
            rootMtime = now;
            vehiclesScanned = true;
            vehiclesScannedDev = g.dev_vehicles;
        }
    }
    static int loadSel = 0;
    if(loadSel >= (int)vehicleNames.size()) { loadSel = (int)vehicleNames.size() - 1; }
    if(loadSel < 0) { loadSel = 0;   }   // an empty list clamps to -1 above; keep valid
    /* Same needle the Load sheet's slot column uses: the roster is 40+ names and
       a combo popup draws only what fits, so a row below the fold is neither
       visible nor clickable. */
    static char vehFilter[128] = "";

    /* Top bar: a fixed top-center window mirroring the HUD, in two lines: Back to game /
       save name / Save / vehicle picker + Load / Clear, then the launch body + scenario
       dropdowns and LAUNCH. */
    drawWin(g, W_VabTopBar, [&] {
        if(ImGui::Button("Back to game##vab")) { vabClose(g); }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(140);
        ImGui::InputText("##savename", g.vab.saveName, sizeof(g.vab.saveName));
        ImGui::SameLine();
        if(ImGui::Button("Save")) { vabSave(g, g.vab.saveName); }
        // Load: replace the build with a named ship; vabLoad points the save name
        // at it, so a following Save round-trips it.
        if(!vehicleNames.empty()) {
            ImGui::SameLine();
            ImGui::SetNextItemWidth(110);
            ImGui::InputText("##vehfilter", vehFilter, sizeof vehFilter);
            ImGui::SameLine();
            const std::string needle = lowerCase(vehFilter);
            std::vector<int> shown;
            for(size_t i = 0; i < vehicleNames.size(); i++) {
                if(needle.empty()
                   || lowerCase(vehicleNames[i]).find(needle) != std::string::npos) {
                    shown.push_back((int)i);
                }
            }
            const bool selShown = std::find(shown.begin(), shown.end(), loadSel)
                               != shown.end();
            ImGui::SetNextItemWidth(160);
            const char *cur = vehicleNames[(size_t)loadSel].c_str();
            if(uiBeginCombo("##vabload", cur,
                            g.dev_vehicles ? ImGuiComboFlags_HeightLarge : 0)) {
                for(int i : shown) {
                    if(ImGui::Selectable(vehicleNames[(size_t)i].c_str(), i == loadSel)) {
                        loadSel = i;
                    }
                }
                if(shown.empty()) {
                    ImGui::TextDisabled("(none match \"%s\")", vehFilter);
                }
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            /* A filter that hides the selected row does not move the selection
               (the Load sheet's rule): Load would otherwise fire on a ship
               nobody picked. */
            ImGui::BeginDisabled(!selShown);
            if(ImGui::Button("Load")) {
                vabLoad(g, vehicleNames[(size_t)loadSel].c_str());
            }
            ImGui::EndDisabled();
        } else {
            ImGui::SameLine();
            ImGui::TextDisabled("(no ships)");
        }
        // Clearing is destructive and the editor has no undo, so it asks first.
        // Disabled on an empty build: there is nothing to confirm.
        ImGui::SameLine();
        ImGui::BeginDisabled(g.vab.build.parts.empty());
        if(ImGui::Button("Clear")) {
            g.ask("Clear the workspace?\n\nEvery part in the build is removed. "
                  "There is no undo. Subassemblies are kept.",
                  {"Clear", "Cancel"},
                  [&g](int choice) {
                      if(choice == 0) { vabClearBuild(g); }
                  });
        }
        ImGui::SetItemTooltip("Remove every part from the build");
        ImGui::EndDisabled();

        // Line 2: where + how to launch (vabLaunch resolves both). Pad scenarios also pick a
        // launch SITE.
        ImGui::SetNextItemWidth(160);
        if(uiBeginCombo("##vabbody", g.vab.bodyName.c_str())) {
            for(size_t i = 0; i < g.sys.bodies.size(); i++) {
                const char *nm = g.sys.bodies[i]->name.c_str();
                if(ImGui::Selectable(nm, g.vab.bodyName == nm)) {
                    g.vab.bodyName = nm;
                    // A site id is only valid on one body; drop a stale pick.
                    g.vab.siteName.clear();
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160);
        if(uiBeginCombo("##vabscn", g.vab.scenarioName.c_str())) {
            for(size_t i = 0; i < scenario_count(); i++) {
                const char *nm = scenario_name_at(i);
                /* Dev beds are hidden without --dev-scenarios. A dev bed
                   cannot be re-picked: switching away drops it for good. */
                if(!g.args.dev_scenarios && scenario_dev_only_at(i)) { continue; }
                if(ImGui::Selectable(nm, g.vab.scenarioName == nm)) { g.vab.scenarioName = nm; }
            }
            ImGui::EndCombo();
        }
        // Launch site: only meaningful for pad scenarios. Body-filtered.
        {
            const ScenarioDef *scn = nullptr;
            try { scn = scenario_by_name(g.vab.scenarioName.empty() ? "pad"
                                         : g.vab.scenarioName); }
            catch(...) { scn = nullptr; }
            if(scn != nullptr && scn->on_pad) {
                TerrainBody *hb = g.home;
                if(!g.vab.bodyName.empty()) {
                    if(TerrainBody *b = g.sys.find(g.vab.bodyName)) { hb = b; }
                }
                std::string siteLabel = g.vab.siteName.empty() ? "(default)" : g.vab.siteName;
                if(hb != nullptr) {
                    for(auto *p : hb->pads) {
                        if(p->id == g.vab.siteName) { siteLabel = p->display_name; break; }
                    }
                }
                ImGui::SameLine();
                ImGui::SetNextItemWidth(160);
                // HeightLarge: the default popup is 8 rows and the site list is
                // longer -- e2e vab/1133-a counts the popup's rows (#1275).
                if(uiBeginCombo("##vabsite", siteLabel.c_str(),
                                ImGuiComboFlags_HeightLarge)) {
                    if(hb != nullptr) {
                        for(auto *p : hb->pads) {
                            if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
                            // Unique id: two pads may share a display name.
                            ImGui::PushID(p->id.c_str());
                            /* [runway] / [pad] (#1282): the tag pays here -- the
                               flag decides the spawn pose; siteName keeps p->id. */
                            const std::string row = siteRowLabel(*p);
                            if(ImGui::Selectable(row.c_str(),
                                                 g.vab.siteName == p->id)) {
                                g.vab.siteName = p->id;
                            }
                            ImGui::PopID();
                        }
                    }
                    ImGui::EndCombo();
                }
            }
        }
        ImGui::SameLine();
        if(ImGui::Button("LAUNCH")) { vabLaunch(g); }
    });

    ImGui::SetNextWindowPos(ImVec2(8, 8), ImGuiCond_Once);
    // Resizable: default size at creation, then the user owns the size.
    ImGui::SetNextWindowSize(ImVec2(340, 410), ImGuiCond_FirstUseEver);
    ImGui::Begin("VAB", nullptr);
    ImGui::Text("Vehicle: %s (%d parts)", g.vab.build.name.c_str(),
                (int)g.vab.build.parts.size());
    /* #499: the stability of THIS ASSEMBLY, asked before it meets the air: the
       flight lift loop's own law (drag.h::LiftSlopeSum) at straight-ahead flow, so
       a tail mounted ahead of the wings fails at the bench. Crewed as the launch
       will be (each seat costs one pad suit). It cannot see stall droop or
       rotation -- only the flight number shows that. */
    {
        StaticBuilding *pad = homeCrewPad(g.sys);
        const Part *suit = (pad != nullptr && !pad->crew.empty())
                         ? pad->crew.front() : nullptr;
        const double occupant = (suit != nullptr && suit->def != nullptr)
                              ? partLoadMass(*suit->def) : 0.0;
        const BuildStability stab = buildStability(g.vab.build, occupant,
                                                   g.args.drag_cd,
                                                   g.args.hull_lift_scale);
        if(stab.valid) {
            /* Same +-0.005 verdict as the flight window's SM row (#1106): one law
               must not call the same margin "restoring" and "(neutral)". */
            uiText("Aero: CLa %.1f m2/rad  SM %+.2fm %s",
                        stab.slope, stab.margin,
                        stab.margin > 0.005
                            ? "restoring"
                            : (stab.margin < -0.005 ? "diverging" : "neutral"));
        } else {
            /* Dashed, not zeroed: LiftSlopeSum::usable refuses to quote where the
               average of a cancelled sum landed (#454's lie). Registered like the
               row above so the pair has one channel (#601). */
            uiTextDisabled("Aero: CLa %.1f m2/rad  SM -", stab.slope);
        }
        /* #1108: hull lift priced through the flight pass's own silhouette chain,
           so the pad and the flight answer with one law. The row stays because the
           split is the fact a builder cannot guess: an entirely-shadowed hull shows
           the air nothing, so two opted-in hulls can price as ONE (res/ships/
           two_hulls.json). The pad poses alpha 0, no wind, and projects parts on
           the pad -- not the parts in flight. */
        if(stab.hullParts > 0) {
            uiText("Aero: hulls %d of %d lift, CLa %.1f",
                   stab.hullSeen, stab.hullParts, stab.hullSlope);
        }
    }
    /* #644: the electrical counterpart of the Aero row -- buildPower() sums the
       same accessors powerTick() does (#575), so a term is never stated two ways.
       Rows stay near the Aero row's length: the window opens 340px and imgui
       clips rather than wraps. The presence test is Vehicle::ecSystemPresent's.
       One term has no watt spelling on the pad: a solar panel's watts are the hull's
       star sample, which the VAB does not have, so it shows as an aperture (#1050). */
    {
        const BuildPower pw = buildPower(g.vab.build);
        if(Vehicle::ecSystemPresent(pw.genW, pw.constW, pw.storeWh, pw.apertureM2)) {
            /* Whole watts: this is a build-time estimate, and quoting the debug block's
               decimals would only invite reading the two printings as one. */
            uiText("EC: gen %.0f W  const %.0f W  store %.0f Wh",
                   pw.genW, pw.constW, pw.storeWh);
            if(pw.apertureM2 > 0.0) {
                /* Says "no sun here" because both verdicts below are struck without it:
                   a panelled hull may well pay all of that in flight, and the pad cannot
                   know which way it will point. */
                uiText("EC: solar %.1f m^2 (no sun on the pad)", pw.apertureM2);
            }
            /* Rated, and saying so: #642's gate weighs the rating, while the bill is
               whatever the drums deliver, which no build screen can know. */
            uiText("EC: wheels %.0f W rated", pw.wheelRatingW);
            /* Verdicts, only when bad. First: the at-rest balance (a hull that
               commands nothing bills no drums, #647). Guarded at 1 W because the
               row prints whole watts -- a sub-watt drain would read "drains 0 W". */
            if(const double burn = pw.constW - pw.genW; burn >= 1.0) {
                uiText("EC: at rest drains %.0f W, %.0f h aboard", burn, pw.storeWh / burn);
            }
            /* Second: powerTick's own gate (gen must cover const + rated drums) at
               the worst the drums can ask. Over that line a hull still steers, on
               its store, until the brown-out latch closes it (#642, #654). */
            if(const double need = pw.constW + pw.wheelRatingW; pw.genW < need) {
                if(pw.storeWh > 0.0) {
                    uiText("EC: full drums need %.0f W, store runs them", need);
                } else {
                    uiText("EC: full drums need %.0f W, nothing stored", need);
                }
            }
        }
    }
    // Parts are selected by clicking them in the 3D view; the panel below acts on that
    // selection.
    if(g.vab.selected >= 0 && (size_t)g.vab.selected < g.vab.build.parts.size()) {
        ImGui::Separator();
        const int sel = g.vab.selected;
        BuildPart &bp = g.vab.build.parts[(size_t)sel];
        const char *selName = bp.def != nullptr ? bp.def->label().c_str() : "?";
        ImGui::Text("selected: %s (%s)", bp.id.c_str(), selName);
        if(sel == 0) {
            ImGui::TextDisabled("root -- cannot rotate or delete");
        } else {
            const bool srf = (bp.attach == AttachMode::Surface);
            if(ImGui::Button("-5##rot")) { g.vab.build.rotatePart(sel, -5.0); }
            ImGui::SameLine();
            if(ImGui::Button("+5##rot")) { g.vab.build.rotatePart(sel, +5.0); }
            ImGui::SameLine();
            ImGui::Text("%s roll: %.0f deg", srf ? "surface" : "stack",
                        srf ? bp.roll : bp.angle);
            int st = bp.stage;
            ImGui::SetNextItemWidth(60);
            if(ImGui::InputInt("stage##sel", &st, 1, 1)) {
                /* Clamped at both ends: a label outside the ship's own sequence
                   becomes the top of its staging order (vehicle.cpp:1650). #517
                   removed the cost reason for this ceiling, not the reason. */
                st = std::clamp(st, 1, kMaxStage);
                if(st != bp.stage) {
                    /* Recorded by ID, not `sel`: the ops under this box swap the
                       parts vector (#1013). `typed` makes a held arrow one undo. */
                    recordStagingEdit(g.vab.stagingUndo, {{sel, bp.id, bp.stage, st}}, true);
                    bp.stage = st;
                }
            }
            // The vab ops swap the parts vector (the bp reference dies with it).
            if(ImGui::Button("Detach subtree")) { vabDetachSelected(g); }
            ImGui::SameLine();
            if(ImGui::Button("Delete##sel")) { vabDeleteSelected(g); }
        }
    }
    ImGui::Separator();
    /* Fuel links: virtual from->to edges (no pose, no stage), added with a two-click 3D
       pick. */
    if(ImGui::Button(g.vab.linkMode ? "Cancel fuel link" : "Add fuel link")) {
        g.vab.linkMode = !g.vab.linkMode;
        g.vab.linkFromId.clear();
    }
    if(g.vab.linkMode) {
        if(g.vab.linkFromId.empty()) {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f),
                               "click the SOURCE part (fuel flows out of it)");
        } else {
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f),
                               "%s feeds ... click the DESTINATION",
                               g.vab.linkFromId.c_str());
        }
    }
    for(size_t i = 0; i < g.vab.build.fuelLinks.size(); i++) {
        const BuildShip::FuelLink &fl = g.vab.build.fuelLinks[i];
        char label[256];
        snprintf(label, sizeof(label), "%s -> %s##fl%d", fl.from.c_str(),
                 fl.to.c_str(), (int)i);
        const bool sel = (g.vab.linkSel == (int)i);
        if(ImGui::Selectable(label, sel)) {
            g.vab.linkSel = sel ? -1 : (int)i;
            g.vab.selected = -1;
        }
        if(ImGui::IsItemHovered()) { hoveredLink = (int)i; }
    }
    if(g.vab.linkSel >= 0 && (size_t)g.vab.linkSel < g.vab.build.fuelLinks.size()) {
        if(ImGui::Button("Delete link")) { vabDeleteSelected(g); }
    }
    ImGui::Separator();
    /* Subassemblies: multi-part subtrees detached instead of deleted (Del); a lone part
       just deletes. Arming one places COPIES of the whole tree. */
    ImGui::Text("Subassemblies");
    int dropAsm = -1;
    for(size_t i = 0; i < g.vab.subassemblies.size(); i++) {
        const VabState::Subassembly &sa = g.vab.subassemblies[i];
        char label[256];
        snprintf(label, sizeof(label), "%s (%d parts)##asm%zu", sa.name.c_str(),
                 (int)sa.ship.parts.size(), i);
        const bool armed = (g.vab.armedAsm == (int)i);
        if(ImGui::Selectable(label, armed)) {
            if(armed) {
                g.vab.armedAsm = -1;
            } else {
                g.vab.armedAsm = (int)i;
                g.vab.armed.clear();      // exclusive with a catalog part
                g.vab.ghostRoll = 0.0;
            }
        }
        ImGui::SameLine();
        char xl[32];
        snprintf(xl, sizeof(xl), "x##asm%zu", i);
        if(ImGui::SmallButton(xl)) { dropAsm = (int)i; }
    }
    if(dropAsm >= 0) {   // erase AFTER the loop (indices drive the widgets)
        g.vab.subassemblies.erase(g.vab.subassemblies.begin() + dropAsm);
        if(g.vab.armedAsm == dropAsm) { g.vab.armedAsm = -1; }
        else if(g.vab.armedAsm > dropAsm) { g.vab.armedAsm--; }
    }
    if(g.vab.subassemblies.empty()) {
        ImGui::TextDisabled("select a part with children -> Detach (Del)");
    } else if(g.vab.armedAsm >= 0) {
        ImGui::TextColored(ImVec4(0.6f, 1.0f, 0.6f, 1.0f),
                           "placing copies -- hover a port/surface, LMB; Esc stops");
    }
    ImGui::End();

    // Palette: arm a catalog part, then hover the ship and LMB to place it (snaps to the
    // hovered stack port, or surface-attaches). Hover/ghost targeting comes from the 3D
    // pick, so list hover must not overwrite g.vab.hover.
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 290, 8),
                            ImGuiCond_Once);
    // Resizable: default size at creation, then the user owns it. A negative child height
    // is an offset from the bottom edge. The list is reserved at its max so the window
    // needs no scrollbar.
    ImGui::SetNextWindowSize(ImVec2(280, 660), ImGuiCond_FirstUseEver);
    ImGui::Begin("Palette", nullptr);
    const float below = ImGui::GetStyle().ItemSpacing.y * 9.0f + 1.0f
        + ImGui::GetTextLineHeight()
        + ImGui::GetFrameHeight() * 3.0f
        + ImGui::GetTextLineHeight() * 4.0f;
    ImGui::BeginChild("palette_parts", ImVec2(0.0f, -below), true);
    for(size_t i = 0; i < g.parts.parts.size(); i++) {
        const PartDef &pd = g.parts.parts[i];
        if(pd.fuel_link) { continue; }
        /* A kerbal is a person, not a component: it belongs to a seat or to the
           roster, never to a build. Offering it lets a player root a ship on one
           and reach a state the spawner refuses (a Kerbal vehicle is one part). */
        if(pd.type == "kerbal") { continue; }
        const bool armed = (g.vab.armed == pd.name);
        // Display name (falling back to the machine id); the ##id keeps the ImGui id unique.
        char lbl[256];
        snprintf(lbl, sizeof(lbl), "%s##%s",
                 pd.label().c_str(),
                 pd.name.c_str());
        if(ImGui::Selectable(lbl, armed)) {
            g.vab.armed = armed ? std::string("") : pd.name;
            g.vab.armedAsm = -1;     // exclusive with a subassembly
            g.vab.ghostRoll = 0.0;   // a fresh part starts unrolled
        }
    }
    ImGui::EndChild();
    ImGui::Separator();
    // Radial symmetry for SURFACE placing: N copies ringing the hovered parent's long
    // axis. Stack ports are singletons, so it does not apply there.
    ImGui::Text("Symmetry");
    for(int n = 1; n <= 8; n++) {
        if(n > 1) { ImGui::SameLine(0, 3); }
        char lbl[12];
        snprintf(lbl, sizeof(lbl), "%d##sym", n);
        if(ImGui::Selectable(lbl, g.vab.symmetry == n, 0, ImVec2(21, 0))) {
            g.vab.symmetry = n;
        }
    }
    ImGui::Checkbox("Snap distance 10cm (Alt bypasses)", &g.vab.snapLen);
    ImGui::Checkbox("Snap angle 10deg (Alt bypasses)", &g.vab.snapAng);
    const bool asmArmed = g.vab.armedAsm >= 0
        && (size_t)g.vab.armedAsm < g.vab.subassemblies.size();
    if(asmArmed || !g.vab.armed.empty()) {
        if(asmArmed) {
            ImGui::Text("armed: %s",
                        g.vab.subassemblies[(size_t)g.vab.armedAsm].name.c_str());
        } else {
            // g.vab.armed holds the catalog id; show its display name.
            const PartDef *ad = g.parts.find(g.vab.armed);
            ImGui::Text("armed: %s",
                        ad != nullptr ? ad->label().c_str()
                                      : g.vab.armed.c_str());
        }
        if(g.vab.ghostValid) {
            ImGui::Text("roll: %.0f deg (Q/E)", g.vab.ghostRollUsed);
            if(g.vab.symmetry > 1) {
                if(g.vab.ghostSurface) {
                    ImGui::Text("placing x%d around the parent axis",
                                1 + (int)g.vab.ghostClones.size());
                } else {
                    ImGui::TextDisabled("stack port: symmetry n/a");
                }
            }
        }
        if(g.vab.build.parts.empty()) {
            ImGui::TextDisabled("LMB: anchor the ROOT at the origin");
        } else {
            ImGui::TextDisabled("hover a port/surface, LMB to place");
        }
    } else {
        ImGui::TextDisabled("pick a part to arm");
    }
    ImGui::End();

    // The part dossier, if a part was right-clicked (vabPickPart).
    drawVabPartWindow(g);

    /* Staging table: one row per stage period (flight order), with vacuum delta-v and TWR
       against the SURFACE GRAVITY OF THE BODY THIS BUILD LAUNCHES FROM (fuel links
       honoured). The gravity follows the top bar's launch-body dropdown, not home: the
       min-TWR "cannot lift off" verdict belongs to the launch body. */
    /* The launch body, resolved outside the window: the cache refresh below needs
       gLaunch even when the Staging window is closed, because the fuel-link overlay
       draws either way. */
    TerrainBody *lbody = g.sys.home;
    if(!g.vab.bodyName.empty()) {
        if(TerrainBody *b = g.sys.find(g.vab.bodyName)) { lbody = b; }
    }
    /* No fallback gravity: the loader refuses a system whose home body is missing
       (system.cpp), so a null launch body is a bug here, not a world to print a
       made-up 9.81 for. */
    assert(lbody != nullptr);
    const double gLaunch = lbody != nullptr ? lbody->g : 0.0;
    /* One signature per frame, whichever reader asks first. Memoising is only sound
       while nothing between the two readers edits the build: the two whole-stack
       buttons sit above the cache call (they write before it takes the key), the
       ladder sets `ladderEdited` and the frame drops the memo (#1022 review). */
    uint64_t frameSig = 0;
    bool frameSigDone = false;
    auto frameSigOnce = [&]() {
        if(!frameSigDone) {
            frameSigDone = true;
            frameSig = stagingSignature(g.vab.build, gLaunch, g.args.exhaust_scale);
        }
        return frameSig;
    };
    /* The ladder (#1022): one rung per label, bottom-up the way the rocket stands --
       the FIRST press at the bottom rung. Drawn BEFORE the Delta-v table because
       draw order is call order (uiwins.h:21) and this window writes to the build,
       so it takes the frame's signature first. */
    bool ladderEdited = false;
    drawWin(g, W_Staging, [&] {
        /* Rows set this as the mouse passes them; clearing it at the top of the body is what
           stops a tint outliving the row it came from. */
        g.vab.listHover = -1;
        if(g.vab.build.parts.empty()) {
            ImGui::TextDisabled("empty build -- place a part");
            return;
        }
        /* The two whole-stack buttons (#1012, #1013): they answer a different
           question than the part's number box, and the undo covers both. */
        if(ImGui::Button("Auto-stage")) {
            StagingPlan plan = autoStage(g.vab.build, g.vab.fuelStaging, g.vab.stageFromScratch);
            /* A plan's note runs past 160 characters -- twice the screen in the
               toast font (#1027) -- so the banner says what happened and the note
               goes to the log under [autostage], NOT [toast] (which the e2e `toast`
               list reads as "what the player saw"). */
            auto logNotes = [&plan] {
                for(const std::string &n : plan.notes) { printf("[autostage] %s\n", n.c_str()); }
                fflush(stdout);
            };
            if(!plan.applied) {
                /* The build is untouched, so Undo still points at the player's own
                   last edit. Two verdicts: no decoupler is not broken, it is a
                   single stage. */
                if(plan.refusal == StagingPlan::Refusal::NoDecoupler) {
                    g.toast("Auto-stage: this ship has no decoupler to split");
                } else {
                    g.toast("Can't auto-stage this ship");
                }
                logNotes();
            } else if(plan.changes.empty()) {
                g.toast("Auto-stage: those labels already match the stack");
                logNotes();
            } else {
                /* The plan IS the undo record. Not `typed`: one Ctrl+Z must not take
                   back the player's own retype above it. */
                const int moved = (int)plan.changes.size();
                recordStagingEdit(g.vab.stagingUndo, std::move(plan.changes), false);
                g.toast("Auto-staged %d part%s from the stack -- Ctrl+Z to take it back",
                        moved, moved == 1 ? "" : "s");
                logNotes();
            }
        }
        ImGui::SameLine();
        /* The stack is read BEFORE the click: taking the last edit back empties it,
           and EndDisabled() would never run -- imgui asserts on that. */
        const bool canUndo = !g.vab.stagingUndo.empty();
        if(!canUndo) { ImGui::BeginDisabled(); }
        if(ImGui::Button("Undo staging")) { vabUndoStaging(g); }
        if(!canUndo) { ImGui::EndDisabled(); }
        ImGui::SameLine();
        /* The chord read out of the key map, not spelled out: the slot is rebindable. */
        {
            const auto &bb = g.binds.perSlot[(size_t)Slot::UndoStaging];
            ImGui::TextDisabled("%s", bb.empty() ? "(unbound)" : bindLabel(bb[0]).c_str());
        }
        /* Two switches under the buttons (#1035, #1031). Both always drawn: a
           control that appears and disappears is one the player cannot find. */
        bool scratch = g.vab.stageFromScratch;
        if(ImGui::Checkbox("Stage from scratch", &scratch)) { g.vab.stageFromScratch = scratch; }
        /* Where Auto-stage should read the press order from -- the fuel chain's drain order, or the
           part tree's depth. The link count beside it explains a switch that changes nothing on a
           single-chain ship. */
        bool fs = g.vab.fuelStaging;
        if(ImGui::Checkbox("Fuel link staging", &fs)) { g.vab.fuelStaging = fs; }
        ImGui::SameLine();
        const int nLinks = (int)g.vab.build.fuelLinks.size();
        ImGui::TextDisabled("%d fuel link%s", nLinks, nLinks == 1 ? "" : "s");
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        const std::vector<StagingLabel> &grp = g.vab.stagingGroups;
        if(grp.empty()) { return; }
        /* The groups hold raw indices into parts -- the same tripwire as the overlay's
           partIndex memo (#527): count them BEFORE the loop, or the assert is a
           post-mortem, not a guard. */
        size_t grouped = 0;
        for(const StagingLabel &L : grp) { grouped += L.parts.size(); }
        assert(grouped == g.vab.build.parts.size());
        if(ImGui::BeginTable("staging_ladder", 3,
                             ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg
                             | ImGuiTableFlags_SizingStretchProp)) {
            /* No scroll bar, deliberately: a scrollable table registers rows under
               staging_ladder_<hash> ids, and a --ui-click path built on a hash
               breaks whenever the table changes shape. */
            ImGui::TableSetupColumn("Stage", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26.0f);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26.0f);
            /* Ascending, so the first press lands on the bottom rung (#1022). */
            for(size_t gi = 0; gi < grp.size(); gi++) {
                const StagingLabel &L = grp[gi];
                char bid[64];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                uiText("label %d", L.stage);
                ImGui::TableNextColumn();
                snprintf(bid, sizeof bid, "^##rung%d", L.stage);
                if(ImGui::SmallButton(bid)) {
                    vabStepStageRung(g, L.stage, -1);
                    ladderEdited = true;
                }
                ImGui::TableNextColumn();
                snprintf(bid, sizeof bid, "v##rung%d", L.stage);
                if(ImGui::SmallButton(bid)) {
                    vabStepStageRung(g, L.stage, +1);
                    ladderEdited = true;
                }
                for(size_t k = 0; k < L.parts.size(); k++) {
                    const int idx = L.parts[k];
                    const BuildPart &bp = g.vab.build.parts[(size_t)idx];
                    /* Only the parts that answer at a press; a label on anything else
                       fires nothing. Not inert at the ladder's ends (#1023). */
                    if(stageRoles(bp.def) == 0u) { continue; }
                    bool rowHover = false;
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    /* The display label; the id rides the REGISTRY only (uiTextId,
                       #1022) -- two rows of the same def would register identically. */
                    uiTextId(bp.def != nullptr ? bp.def->label().c_str() : "?",
                             bp.id.c_str());
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    ImGui::TableNextColumn();
                    snprintf(bid, sizeof bid, "^##%s", bp.id.c_str());
                    if(ImGui::SmallButton(bid)) {
                        vabStepStage(g, idx, -1);
                        ladderEdited = true;
                    }
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    ImGui::TableNextColumn();
                    snprintf(bid, sizeof bid, "v##%s", bp.id.c_str());
                    if(ImGui::SmallButton(bid)) {
                        vabStepStage(g, idx, +1);
                        ladderEdited = true;
                    }
                    /* The whole row, not just the name: the buttons are where the hand
                       is, and a tint that drops out there reads as a wrong part. */
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    if(rowHover) { g.vab.listHover = idx; }
                }
            }
            ImGui::EndTable();
        }
    });
    /* A step button writes AFTER this window takes the frame's key, so hand the
       change on instead of letting later readers reuse a pre-click signature. The
       ladder shows the rung the part left until next frame: cheaper than
       rebuilding the groups twice per click. */
    if(ladderEdited) { frameSigDone = false; }

    /* What each stage COSTS (#948). The labels themselves, the parts that answer at each
       and the verdicts on the ordering all moved out of this window (#1022, #1010): a
       read-out and an editor want different shapes. */
    drawWin(g, W_DeltaV, [&] {
        char gbuf[32];
        ImGui::Text("TWR on %s  (g = %s)",
                    lbody != nullptr ? lbody->name.c_str() : "?",
                    fmt_accel(gLaunch, gbuf, sizeof gbuf));
        if(g.vab.build.parts.empty()) {
            ImGui::TextDisabled("empty build -- place a part");
            return;
        }
        /* Recompute only when the build changed (#293): the burn sim is the most
           expensive thing in the editor. The signature hashes exactly what
           computeStaging reads, so an edit that cannot move a number (a rotate)
           correctly misses the cache refresh. */
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        const std::vector<StageRow> &rows = g.vab.stagingRows;
        if(rows.empty()) {
            ImGui::TextDisabled("nothing to stage");
            return;
        }
        if(ImGui::BeginTable("staging_table", 5,
                             ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg
                             | ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableSetupColumn("Stage", ImGuiTableColumnFlags_WidthFixed, 48.0f);
            ImGui::TableSetupColumn("dv m/s", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("min TWR", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("max TWR", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("mass kg", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            double totalDv = 0.0;
            /* Bottom-up: rows[] is FLIGHT order (rows[0] is the first press), so
               back-to-front puts the boosters at the bottom, the way the rocket
               stands (#1022). */
            for(size_t i = rows.size(); i-- > 0;) {
                const StageRow &r = rows[i];
                totalDv += r.deltaV;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                /* The label cell registers, the numbers do not: a stage number is
                   the one cell unique per row, and plain Text is invisible to
                   --ui-list (uiinput.cpp). */
                uiText("%d%s", r.stage, r.drops ? "" : " *");
                ImGui::TableNextColumn();
                uiText("%.0f", r.deltaV);
                ImGui::TableNextColumn();
                if(r.minTWR > 0.0) {
                    // Red when the stack cannot lift off the pad.
                    if(r.minTWR < 1.0) {
                        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f),
                                           "%.2f", r.minTWR);
                    } else {
                        ImGui::Text("%.2f", r.minTWR);
                    }
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableNextColumn();
                if(r.maxTWR > 0.0) {
                    ImGui::Text("%.2f", r.maxTWR);
                } else {
                    ImGui::TextDisabled("--");
                }
                ImGui::TableNextColumn();
                ImGui::Text("%.0f -> %.0f", r.massStart, r.massEnd);
            }
            ImGui::EndTable();
            ImGui::Text("total dv: %.0f m/s", totalDv);
            ImGui::TextDisabled("* final burn (no separation)");
            /* The order verdicts (#1010) stayed in validateStaging, reached via
               --stage-dump / --fleet-report; the by-label view (#1011) is the
               Staging window now (#1022). */
        }
    });

    /* Fuel-link overlay lines (drawn last, foreground layer: always on top, no depth
       test). Flow reads from a dimmed source half, a bright destination half, an arrowhead. */
    if(g.camera != nullptr && !g.vab.build.fuelLinks.empty()) {
        /* Cached lookups, not a scan per link (#527): both arms resolve every link
           to the same pair of parts, which is what makes the comparison mean anything. */
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        /* Memoised signature: sound only while nothing between the two readers
           edits the build. Tripwire: a stale key leaves indices past `parts`. */
        assert(g.vab.partIndex.size() == g.vab.build.parts.size());
        ImDrawList *dl = ImGui::GetForegroundDrawList();
        for(size_t i = 0; i < g.vab.build.fuelLinks.size(); i++) {
            const BuildShip::FuelLink &fl = g.vab.build.fuelLinks[i];
            const BuildPart *from = nullptr, *to = nullptr;
            std::unordered_map<std::string, int>::const_iterator kf = g.vab.partIndex.find(fl.from);
            std::unordered_map<std::string, int>::const_iterator kt = g.vab.partIndex.find(fl.to);
            if(kf != g.vab.partIndex.end()) { from = &g.vab.build.parts[(size_t)kf->second]; }
            if(kt != g.vab.partIndex.end()) { to = &g.vab.build.parts[(size_t)kt->second]; }
            if(from == nullptr || to == nullptr) { continue; }
            double ax = 0, ay = 0, bx = 0, by = 0;
            if(!projectPixel(g, from->localPos, ax, ay)) { continue; }
            if(!projectPixel(g, to->localPos, bx, by)) { continue; }
            const ImVec2 A((float)ax, (float)ay), B((float)bx, (float)by);
            const ImVec2 mid((A.x + B.x) * 0.5f, (A.y + B.y) * 0.5f);
            const float len = sqrtf((B.x - A.x) * (B.x - A.x)
                                    + (B.y - A.y) * (B.y - A.y));
            const bool hl = (g.vab.linkSel == (int)i) || (hoveredLink == (int)i);
            const ImU32 dimC = hl ? IM_COL32(120, 200, 255, 130)
                                  : IM_COL32(255, 190, 60, 80);
            const ImU32 litC = hl ? IM_COL32(150, 215, 255, 255)
                                  : IM_COL32(255, 200, 60, 220);
            const float th = hl ? 3.0f : 2.0f;
            dl->AddLine(A, mid, dimC, th);
            dl->AddLine(mid, B, litC, th);
            if(len > 24.0f) {
                const ImVec2 d((B.x - A.x) / len, (B.y - A.y) / len);
                const ImVec2 p(-d.y, d.x);
                dl->AddTriangleFilled(
                    ImVec2(mid.x + d.x * 10.0f, mid.y + d.y * 10.0f),
                    ImVec2(mid.x - d.x * 2.0f + p.x * 6.0f,
                           mid.y - d.y * 2.0f + p.y * 6.0f),
                    ImVec2(mid.x - d.x * 2.0f - p.x * 6.0f,
                           mid.y - d.y * 2.0f - p.y * 6.0f),
                    litC);
            }
        }
    }
}

// ---- Tracking Station windows --------------------------------------------
// Copies of the flight Ship List and Orbital Map, each renamed to its own window id so
// the Tracking versions can diverge.

void drawTrackingShipList(Game &g) {
    Vehicle *ship = g.ship;
    std::vector<Vehicle *> &vehicles = g.vehicles;
    drawWin(g, W_TrackingShipList, [&] {
    // Back to the hub (the frame below); Esc does the same (trackingKeyActions).
    if(ImGui::Button("Back to Space Center")) {
        popScene(g);
    }
    ImGui::Separator();
    /* Walked by index because a row's "x" erases from the live list; the loop
       stops the moment a row really goes away, so no index is reused. */
    bool removed = false;
    for(size_t i = 0; i < vehicles.size() && !removed; i++) {
        Vehicle *v = vehicles[i];
        const bool active = (v == ship);
        ImGui::PushID((void*)v);
        /* Every row is a controllable vessel: a seated kerbal is a seat on its
           capsule's Part (part.h), not a vehicle. */
        if(active) {
            ImGui::PushStyleColor(ImGuiCol_Button,
                                 ImVec4(0.30f, 0.45f, 0.70f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                 ImVec4(0.35f, 0.50f, 0.75f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                                 ImVec4(0.40f, 0.55f, 0.80f, 1.0f));
        }
        if(ImGui::Button(v->displayName().c_str())) {
            g.select_vehicle(v);
        }
        if(active) {
            ImGui::PopStyleColor(3);
        }
        if(!v->isEva()) {
            ImGui::SameLine();
            char rm_id[256];
            snprintf(rm_id, sizeof(rm_id), "x##rm_%s", v->displayName().c_str());
            if(ImGui::SmallButton(rm_id)) {
                /* Only a real removal stops the list (and hides "Fly"):
                   a refusal toasts and leaves the row in place. */
                removed = g.ui_remove_vehicle(v);
            }
        }
        if(active && !removed) {
            // Fly: only drawn for the active ship, so enterFlight just collapses the stack to the
            // live flight (syncShipFocus does the re-centering).
            ImGui::SameLine();
            if(ImGui::SmallButton("Fly")) {
                enterFlight(g);
                g.syncShipFocus();
            }
        }
        ImGui::PopID();
    }
    ImGui::Separator();
    ImGui::Text("click name - select    x - remove (not crew)");
    });
}

void drawTrackingMap(Game &g) {
    /* fitMapView pairs a body with the conic in g.hud.view, which carries the hull
       the STATE pass saw -- re-take the snapshot before pairing it (#810). */
    syncShipView(g);
    TransferPlanner &planner = g.xferPlanner;
    Vehicle *ship = g.ship;
    OrbitElements &o = g.hud.view.o;
    double &mu = g.hud.view.mu;
    glm::dvec3 &orbit_pos = g.hud.view.orbit_pos;
    glm::dvec3 &orbit_vel = g.hud.view.orbit_vel;
    float &map_scale = g.map.scale;
    int &map_plane = g.map.plane;
    ImVec2 &map_pan = g.map.pan;
    auto xferTarget = [&] { return planner.target(); };   // resolved per read (#392)

    /* Full-screen and chrome-less: the map IS the Tracking Station view (no controls --
       they would overflow the auto-fit window off-screen). Diverged from drawUIMap on
       purpose: this one never touches the shared g.map.mode. */
    const ImGuiViewport *tvp = ImGui::GetMainViewport();
    // Edge-to-edge: cancel the slot's margin and zero the window padding.
    const ImVec2 vmarg = ui::Manager::Get().margin;
    ui::Options mapOpts;
    mapOpts.slot = ui::Slot::TopLeft;
    mapOpts.offset = ImVec2(-vmarg.x, -vmarg.y);
    mapOpts.fixed = true;   // re-placed every frame; not movable or resizable
    mapOpts.default_open = true;
    mapOpts.flags = ImGuiWindowFlags_NoDecoration |
                    ImGuiWindowFlags_NoBringToFrontOnFocus;
    // Width and height INDEPENDENTLY (not a square), so a wide screen is covered edge to
    // edge.
    const float mapW = tvp->WorkSize.x;
    const float mapH = tvp->WorkSize.y;
    // Zero padding + opaque BLACK canvas: the map meets the loop's black Sky clear,
    // so the auto-fit shortfall shows no seam. Pushed before drawWin so
    // contrastingColor(WindowBg) picks light ink.
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, 1.0f));
    drawWin(g, W_TrackingMap, mapOpts, [&] {
        // The focus body: the ship's parent when there is one, else home (a new game before
        // its first launch). Ship-specific bits are absent then.
        TerrainBody *focus = ship ? ship->m_parent : g.home;
        // Same fit as the flight map. With no ship, g.hud.view describes a dead
        // vessel, so the fit falls back to the body's own disk.
        fitMapView(g.map, *focus, ship ? &g.hud.view : nullptr);

        // Empty with no ship.
        bool closed = false;
        const std::vector<glm::dvec3> *traj_pts = nullptr;
        glm::dvec3 peri_p, apo_p, tmp;
        bool have_peri = false, have_apo = false;
        if(ship) {
            closed = (o.traj == TrajectoryClass::Elliptic);
            if(closed) {
                // Per-ship cache, trusted only while on rails; off rails re-sample every frame.
                // Fixed N: shared with the Surface Map.
                const int N = 64;
                traj_pts = &orbit_caches[(const void *)ship].sample(
                    orbit_pos, orbit_vel, mu, N, ship->onRails);
            } else {
                const double r_cap = std::max<double>(
                    (double)std::max(mapW, mapH) * map_scale,
                    std::max(4.0 * o.periapsis_r, o.distance));
                const int N = 64;
                traj_pts = &orbit_caches[(const void *)ship].sampleOpen(
                    orbit_pos, orbit_vel, mu, N, r_cap);
            }
            if(closed) {
                if(o.time_to_peri > 0.0) {
                    propagateKepler(orbit_pos, orbit_vel, mu, o.time_to_peri, peri_p, tmp);
                    have_peri = true;
                }
                if(o.time_to_apo > 0.0) {
                    propagateKepler(orbit_pos, orbit_vel, mu, o.time_to_apo, apo_p, tmp);
                    have_apo = true;
                }
            } else {
                const glm::dvec3 h = glm::cross(orbit_pos, orbit_vel);
                const double hl = glm::length(h);
                if(hl > 1e-9) {
                    const glm::dvec3 evec =
                        glm::cross(orbit_vel, h)/mu - orbit_pos/o.distance;
                    const double el = glm::length(evec);
                    if(el > 1e-9) {
                        peri_p = (o.periapsis_r / el) * evec;
                        have_peri = true;
                    }
                }
            }
        }

        // The map plane: a normal in the focus's inertial frame. "Orbital" needs a ship, so
        // without one it stays on the default (rail) plane; "Target orbit" needs one too, and
        // without a ship the view's stale target normal must not leak into the basis.
        glm::dvec3 plane_n, plane_x;
        mapPlaneBasis(focus->frame, orbit_pos, orbit_vel, ship != nullptr,
                      map_plane, ship ? g.hud.view.target_h_hat : glm::dvec3(0.0),
                      plane_n, plane_x);

        // The map fills the window (the whole viewport); the focus sits at its centre plus
        // the pan offset.
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const float center_x = p0.x + mapW * 0.5f;
        const float center_y = p0.y + mapH * 0.5f;

        ImGui::InvisibleButton("##mapnav", ImVec2(mapW, mapH));
        const bool over_map = ImGui::IsItemHovered();
        const ImGuiIO &g_io = ImGui::GetIO();
        if(over_map && g_io.MouseWheel != 0.0f) {
            // Wheel zooms to the cursor; wheel UP zooms IN (scale = m/px goes down).
            const float factor = (g_io.MouseWheel > 0.0f) ? 0.8f : 1.25f;
            const float old_scale = map_scale;
            float new_scale = old_scale * factor;
            if(new_scale < kMapMinScale) { new_scale = kMapMinScale; }
            if(new_scale > kMapMaxScale) { new_scale = kMapMaxScale; }
            const ImVec2 mouse = ImGui::GetMousePos();
            const float u = mouse.x - (center_x + map_pan.x);
            const float v = mouse.y - (center_y + map_pan.y);
            map_pan.x = (mouse.x - u * old_scale / new_scale) - center_x;
            map_pan.y = (mouse.y - v * old_scale / new_scale) - center_y;
            map_scale = new_scale;
            g.map.posed = true;
        }
        if(ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
            map_pan.x += g_io.MouseDelta.x;
            map_pan.y += g_io.MouseDelta.y;
            g.map.posed = true;
        }

        OrbitMap proj;
        proj.cx = center_x + map_pan.x;
        proj.cy = center_y + map_pan.y;
        proj.scale = map_scale;
        proj.setPlane(plane_n, plane_x);

        const ImVec4 bg = ImGui::GetStyle().Colors[ImGuiCol_WindowBg];
        const ImU32 ink       = contrastingColor(bg);
        const ImU32 col_ship  = ImGui::GetColorU32(ImVec4(0.20f, 0.80f, 0.40f, 1.0f));
        const ImU32 col_apsis = col_ship;  // periapsis / apoapsis: part of your orbit
        const ImU32 col_vessel = ImGui::GetColorU32(ImVec4(1.00f, 0.62f, 0.22f, 1.0f));
        const ImU32 col_child = ImGui::GetColorU32(ImVec4(0.55f, 0.55f, 0.55f, 1.0f));
        // Asteroid and comet rails: one offset off whichever canvas this window
        // draws on (see drawSystemBodyOrbits).
        const ImU32 col_minor = ImGui::GetColorU32(quietRgba(bg, kMinorQuiet));
        const ImU32 col_body  = ink;
        const ImU32 col_sel   = ImGui::GetColorU32(ImVec4(0.90f, 0.90f, 0.90f, 1.0f));
        const ImU32 soi_col   = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.30f));
        // The near-body shell ring (science + surface-frame boundary), gray like the SOI.
        const ImU32 shell_col = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.35f));
        const ImU32 col_atmo = ImGui::GetColorU32(ImVec4(0.35f, 0.50f, 0.66f, 0.20f));
        ImDrawList *dl = ImGui::GetWindowDrawList();
        const ImVec2 focus_px = proj.px(glm::dvec3(0.0, 0.0, 0.0));

        TerrainBody *sel_body = nullptr;
        if(const auto *t = xferTarget()) { sel_body = t->body; }

        // SOI ring, faint. Skipped when sub-pixel or far off-view.
        auto draw_soi = [&](const glm::dvec3 &center, double soi_m, ImU32 col) {
            if(soi_m <= 0.0) { return; }
            const float r_px = (float)(soi_m / map_scale);
            if(r_px < 1.0f || r_px > 4000.0f) { return; }
            proj.drawRing(dl, center, soi_m, col, 1.0f);
        };

        // Clipped to the viewport and labels deferred, exactly as the flight map:
        // this window IS the viewport, so it is here for identical behaviour.
        static thread_local MapLabelPass labels;
        labels.reset();
        const MapViewRect view{p0.x, p0.y, p0.x + mapW, p0.y + mapH};
        dl->PushClipRect(p0, ImVec2(p0.x + mapW, p0.y + mapH), true);
        // Drawn before the ship's orbit so the ship sits on top.
        // Belts go down first: orbits and bodies read through them, names come last.
        drawDebrisBelts(g, focus, proj, dl, view, map_scale);
        drawSystemBodyOrbits(g, focus, proj, dl, view, map_scale,
                             sel_body, col_child, col_minor, col_sel, ink,
                             soi_col, labels);
        // The focus body's own SOI -- the gravitational regime in play.
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->frame->soi, soi_col);
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->rot_frame->soi, shell_col);

        // top() is metres above MEAN SEA, so the disk starts at the datum (#406).
        const double atmo_top = focus->surface.atmosphere.top();
        if(atmo_top > 0.0) {
            proj.drawBody(dl, glm::dvec3(0.0, 0.0, 0.0),
                         focus->seaLevelRadius() + atmo_top, col_atmo, 3.0f);
        }
        // The ship's conic is a line, so it belongs under the body discs exactly as the
        // flight map's does; its markers are drawn on top of the discs below.
        if(ship) { proj.drawOrbit(dl, *traj_pts, col_ship, 1.0f, closed); }
        const float focus_r_px = proj.bodyRadiusPx(focus->radius, 3.0f);
        labels.disc(focus_px, focus_r_px, col_body);
        // Tier 0: the focus is drawn in ink, so a name across it is ink on ink.
        labels.block(focus_px, focus_r_px, 0);
        // The lines end here (see the flight map): every body disc lands as one solid
        // layer under the markers and names.
        labels.flushDiscs(dl);

        // The ship itself: a dot with a green ring, the prograde arrow and the apside
        // markers.
        if(ship) {
            const ImVec2 ship_px = proj.px(orbit_pos);
            dl->AddLine(focus_px, ship_px, ink, 1.0f);
            dl->AddCircleFilled(ship_px, 5.0f, ink);
            dl->AddCircle(ship_px, 8.0f, col_ship, 0, 1.5f);
            labels.block(ship_px, 9.0f, kLabelShip);   // see the flight map
            // Prograde (velocity) arrow.
            proj.drawArrow(dl, orbit_pos, orbit_vel, 24.0f, col_ship, 1.5f);
            // Apside markers only mean anything for a non-circular orbit.
            if(o.ecc > 1e-3) {
                if(have_peri) { proj.drawDot(dl, peri_p, 4.0f, col_apsis); }
                if(have_apo)  { proj.drawDot(dl, apo_p,  4.0f, col_apsis); }
            }
            drawMapNodes (proj, dl, o, mu);

            // Every ship in the system -- any SOI: a conic around its OWN central
            // body, projected into the focus's frame. Escaping ships: marker only.
            for(auto *s : g.vehicles) {
                if(s == ship || !s->frame) { continue; }
                Frame *inertial = s->frame->getNonRotFrame();
                const double mu_c = inertial ? inertial->body->mu : 0.0;
                if(!inertial || mu_c <= 0.0) { continue; }
                // The ship's state in its central body's inertial frame.
                const glm::dvec3 tcom = s->get_center_of_mass();
                const glm::dmat3 Oc = s->frame->GetOrientRelTo(inertial);
                const glm::dvec3 r2 = Oc * tcom
                                     + s->frame->GetPositionRelTo(inertial);
                const glm::dvec3 v2 = Oc * (s->GetVel()
                                           + s->frame->GetStasisVelocity(tcom))
                                     + s->frame->GetVelocityRelTo(inertial);
                const int N = 64;
                const std::vector<glm::dvec3> &tpts_c =
                    orbit_caches[(const void *)s].sample(
                        r2, v2, mu_c, N, s->onRails);
                // Into the focus's frame (central body -> focus).
                const glm::dmat3 O = inertial->GetOrientRelTo(focus->frame);
                const glm::dvec3 P = inertial->GetPositionRelTo(focus->frame);
                if(!tpts_c.empty()) {
                    static thread_local std::vector<glm::dvec3> tpts_f;
                    tpts_f.clear();
                    tpts_f.reserve(tpts_c.size());
                    for(const glm::dvec3 &pt : tpts_c) {
                        tpts_f.push_back(O * pt + P);
                    }
                    proj.drawOrbit(dl, tpts_f, col_vessel, 1.0f);
                }
                const ImVec2 tpx = proj.px(O * r2 + P);
                dl->AddCircleFilled(tpx, 3.0f, col_vessel);
                labels.add(tpx, 3.0f, col_vessel, s->displayName().c_str(), kLabelShip);
            }
        }

        /* Stations around the focus body, whether or not a ship is flying: the
           Tracking Station is where a player looks for a station to visit (#872). */
        drawMapStations(g, focus, proj, dl, view, map_scale, labels);

        // Names last: every line in the window is down by now.
        labels.flush(dl, view, focus_px);
        dl->PopClipRect();

        if(!ship) {
            ImGui::Text("No ships yet -- launch one from the VAB.");
        }

    });
    ImGui::PopStyleColor();   // the black map background
    ImGui::PopStyleVar(2);    // WindowBorderSize + WindowPadding
}

// ---- Research Lab windows -------------------------------------------------
// The scene's single window: the science score + the FULL collection log, one row per
// bank. Read-only -- recoverActive grows the log.
// Rows are PRE-BUILT, not rebuilt per frame (#87): researchLabEnter fills g.labRows,
// and the render self-heals if g.science.version differs from g.labRowsVersion.

static void buildAtlasRows(Game &g);

void researchLabEnter(Game &g) {
    const Calendar &cal = g.sys.home ? g.sys.home->cal : Calendar{};
    g.labRows = labEntries(g.science.recovered, cal);
    g.labRowsVersion = g.science.version;
    buildAtlasRows(g);
}

void drawResearchLab(Game &g) {
    drawWin(g, W_ResearchLab, [&] {
        // Back to the hub (the frame below); Esc does the same (labKeyActions).
        if(ImGui::Button("Back to Space Center")) {
            popScene(g);
        }
        // A checkbox rather than the window's X alone: closing it leaves no other way back in.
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
            // Self-heal: rebuild if the career log changed since the rows were built.
            if(g.labRowsVersion != g.science.version) {
                const Calendar &cal =
                    g.sys.home ? g.sys.home->cal : Calendar{};
                g.labRows = labEntries(g.science.recovered, cal);
                g.labRowsVersion = g.science.version;
            }
            // g.labRows is ready (built on entry, or just healed above). The archive outgrows the
            // window, so the child scrolls.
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

// ---- System Atlas (Research Lab) -----------------------------------------
// The system as a tree, one row per body: name, research VALUE tier, APPROACH dv,
// % DISCOVERED; stations (#886) hang under their body. Rows are PRE-BUILT (#87):
// buildAtlasRows fills g.atlasRows on entry, both self-heal on g.science.version.
namespace {
/* Indent per tree depth. imgui clips a Selectable's text with no ellipsis, and the
   list column is only 30% of the window: long names just stop. One knob. */
constexpr int kAtlasIndent = 2;

// A (family, situation) study-slot -- the identity key for the coverage count.
// (Named AtlasSlot: ui::Slot is a different thing in scope.)
struct AtlasSlot {
    std::string type;
    int situation = 0;
    bool operator<(const AtlasSlot &o) const {
        if(type != o.type) { return type < o.type; }
        return situation < o.situation;
    }
};

// Total study-slots across the family table: one slot per situation each family can
// run in.
size_t atlasTotalSlots() {
    size_t total = 0;
    for(const ExperimentDef &d : experimentDefs()) {
        total += (size_t)d.valid_in.size();
    }
    return (total > 0) ? total : 1;   // a missing table must not divide by 0
}

/* The air's mix as SHARES (0..1), biggest gas first (#552 A4b, #630). No authored
   mix shows the dry-air default the loader actually resolved. Normalizing here
   keeps the rule in one place: divide by the mix's own total, so the shares sum to
   100. stable_sort: the dossier claims the ORDER is information. The loader
   (system.cpp) rejects unknown gases, negative/NaN fractions and empty mixes, so
   the asserts state what it guarantees. */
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

/* The dossier: the system JSON read back in friendly units, so the lab can
   sanity-check the flight readouts -- a line disagreeing with what the game flies means
   the DERIVATION is wrong. The orbit is inverted from orb_ang_speed (Kepler III)
   exactly as the loader places the body, with e from the epoch rail's angular momentum. */
/* snprintf plus the one thing it does not do: say how much it WANTED. A dossier row
   is pinned by regex in e2e, and a truncation loses words mid-sentence. assert() is
   live in this build, so an overlong row crashes in front of the test. */
static int fmtRow(char *buf, size_t n, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int want = std::vsnprintf(buf, n, fmt, ap);
    va_end(ap);
    assert(want >= 0 && want < static_cast<int>(n));
    return want;
}


void atlasDossier(const TerrainBody &b, std::vector<AtlasFact> &f) {
    /* v carries the longest row; fmtRow ASSERTS rather than truncating. The room
       (128) is the gap between system.cpp's 110-char provenance cap and the next
       power of two, deliberate rather than measured to the last byte. */
    char v[128], w[64];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    auto head = [&](const char *title) {
        f.push_back(AtlasFact{ title, std::string(), true });
    };

    head("body");
    /* A switch, not a ternary chain: a chain makes any new BodyType answer "planet"
       silently; a switch means the compiler notices. */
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
    // Both at the mean radius under the body's own mu: what a launch must reach, an
    // arrival burn must shed.
    line("escape velocity",
         fmt_speed(std::sqrt(2.0 * b.mu / (double)b.radius), v, sizeof v));
    line("surface orbit",
         fmt_speed(std::sqrt(b.mu / (double)b.radius), v, sizeof v));
    // solar_day_seconds: the measured solar day (#201), not the civil 86400 s day (#202).
    line("day length", b.cal.solar_day_seconds > 0.0
                         ? fmt_time(b.cal.solar_day_seconds, v, sizeof v)
                         : "none (no spin)");
    if(b.rot_frame != nullptr) {
        // The pole IS the spin frame's +Y; initial_orient carries the authored tilt
        // (tilt_azimuth turns the lean's direction, leaving its angle).
        line("axial tilt", fmt_deg(acosUnit(b.rot_frame->initial_orient[1].y), v, sizeof v));
        line("surface shell", fmt_dist(b.rot_frame->soi, v, sizeof v));
    }
    if(b.frame != nullptr) {
        // The star's inertial frame carries the authored universe bound, not an SoI (no
        // parent whose tide could dominate).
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
            // The shell the loader actually BUILT, not the authored mode: a flat-sea
            // body never has one, a mesh body none until its heavy phase lands.
            if(b.ocean != nullptr) {
                line("ocean shell", fmt_dist((double)b.ocean_radius,
                                             v, sizeof v));
            }
        } else { line("seas", "none"); }
        /* authoredPeak(), not `amplitude`: on a mapped body the generator never
           multiplies the map by amplitude, so quoting the authored field stated a
           relief the world does not have. authoredPeak() is that estimate in one
           place: a map answers its own peak plus the residual, a procedural body
           answers amplitude, a banded giant 0. */
        line("relief", fmt_dist((double)b.surface.authoredPeak(), v, sizeof v));
        if(b.ready) {
            // Measured by the heavy pass over the built heightfield, margin included.
            line("highest ground",
                 fmt_dist((double)b.surface.max_height, v, sizeof v));
        }
    }
    const AtmosphereParams &at = b.surface.atmosphere;
    if(at.enabled) {
        line("atmosphere top", fmt_dist(at.top(), v, sizeof v));
        if(!at.layers.empty()) {
            /* A layer table (#552 A4) REPLACES the exponential, so there is no one
               scale height to quote. The row says where the LEVELS sit; the air
               reaches to the "atmosphere top" row above. */
            fmtRow(v, sizeof v, "%d levels to %s", (int)at.layers.size(),
                     fmt_dist(at.layers.back().base_alt, w, sizeof w));
            line("air profile", v);
        } else if(at.scale_height > 0.0) {
            line("scale height", fmt_dist(at.scale_height, v, sizeof v));
        }
        // The block can exist for the drawn rim alone, with no drag air behind it (the two
        // halves are independent).
        if(at.sea_level_density > 0.0) {
            fmtRow(v, sizeof v, "%.3f kg/m3", at.sea_level_density);
            line("air density", v);
            /* What the authored scale height IMPLIES (#552 A2): one exponential IS
               an isothermal atmosphere, so T, p and sound speed follow from H and g.
               A layered body (#552 A4) reads these from the levels at the datum
               instead -- hence the "sea level" vs "isothermal" label. Kelvin first,
               Celsius as a gloss: the law is linear in the ABSOLUTE scale and the
               tests pin K; --drag-log prints plain K (a second unit is a parser's
               bad day). */
            const DragAtmosphere da = dragAtm(at, b);
            const double airK = airTemperature(da, 0.0);
            fmtRow(v, sizeof v, "%.1f K (%.1f C)", airK, celsiusOf(airK));
            line(at.layers.empty() ? "air temp (isothermal)" : "air temp (sea level)", v);
            fmtRow(v, sizeof v, "%.1f kPa", airPressure(da, 0.0) / 1000.0);
            line("air pressure", v);
            fmtRow(v, sizeof v, "%.1f m/s", airSoundSpeed(da, 0.0));
            line("sound speed", v);
            /* #724 rung D: whether this air feels its ground, and how much. The
               datum is an authored figure; the air a hull measures near the ground
               is that profile moved toward the ground by this fraction. */
            if(followAuthored(at.air_follow)) {
                fmtRow(v, sizeof v, "%.3f", at.air_follow);
                line("air coupling", v);
            } else {
                line("air coupling", "-");
            }
            /* WHAT the air is (#552 A4b, #630): the mix is what a body authors;
               molar mass and gamma above are what it resolves to. One row per gas,
               biggest first; a gas authored at zero is skipped, not printed as 0%. */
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
            /* "by mass" stays because the gas rows above are by MOLE (Earth: 20.95%
               O2 by molecules, 23.1% by mass -- side by side with no unit reads like
               a rounding bug). %.4g: a trace atmosphere's oxidizer is a real number
               and "0.0%" reads as a display bug. The jet-runs-here verdict is NOT
               the dossier's: drag.h:jetEngine bills it in flight. */
            if(at.oxidizer_share > 0.0) {
                fmtRow(v, sizeof v, "%.4g%% by mass", 100.0 * at.oxidizer_share);
            } else {
                fmtRow(v, sizeof v, "none");
            }
            line("air oxidizer", v);
            /* THE AIR'S OWN MOTION (#688, #717): one row per authored LEVEL, like
               the gas rows -- a wind is a profile, and the deck is where a hull
               would be. Ground-relative; airspeed lives on the Surface window
               (#717). A row answering for part of the body says which in its label
               (#767). Provenance first (#775): a generated field says so, because
               this window quotes fact sheets. */
            const bool gen_wind = !at.wind_gen_law.empty();
            if(gen_wind) {
                char gv[176];
                /* Report BELTS PER HEMISPHERE, the unit --check prints. The budget
                   case gets its own branch: the Rhines scale asked one count, the
                   64-row cap granted another, and the two numbers travel apart. */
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
            /* A generated table is dozens of rows: print the equatorial belt's
               profile (strongest by construction) and count the rest. An AUTHORED
               table prints every row -- it is what the author claims. */
            int hidden_rows = 0;
            for(const WindLevel &wl : at.wind) {
                if(gen_wind && !(wl.lat0 <= 0.0 && wl.lat1 > 0.0)) { ++hidden_rows; continue; }
                char lab[96];
                const bool all_lat = (wl.lat0 == -90.0 && wl.lat1 == 90.0);
                const bool all_lon = (windRowSpanDeg(wl) >= 360.0);
                /* An antimeridian band stores a start plus an eastward width; echo the
                   authored number (10), not the internal one (370). */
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
                /* The rising component (#767) prints only when a row has one: a
                   permanent ", up 0" is the axis advertising itself. */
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
        /* The deck is authored, baked, rendered -- and it is in the Surface Map's
           ground albedo and not the "bond albedo" row below, so the two disagree
           silently unless this row is here. */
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

    /* STARLIGHT (#687): what the star sends this body and the temperature those
       imply. The distance is the MEAN orbit of the nearest ancestor that orbits the
       star (a moon reads its PLANET's orbit). Flux is top of air, unshadowed.
       Absent values DASH, never print 0.0: A = 0.0 is a real reading (#727), and
       0 K surface temp means "not authored" (Pluto, Titan). The black-body row is
       a global-mean CEILING, not a forecast: the gap to the authored temp is what
       an atmosphere and a rotation do, which nothing here models. */
    head("starlight");
    const TerrainBody *sun = nullptr;
    const Frame *link = nullptr;      // the frame whose parent IS the star
    for(const Frame *f = b.frame; f != nullptr; f = f->parent) {
        if(f->parent == nullptr || f->parent->body == nullptr) { break; }
        if(f->parent->body->isStar()) { sun = f->parent->body; link = f; break; }
    }
    if(b.isStar()) {
        /* A star's authored T is its PHOTOSPHERE -- the number every flux in the
           system follows from (L = 4 pi R^2 sigma T^4) -- not a ground a radiometer
           sits on. Hence no black-body row: a star IS the black body. */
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
            // Values only in the atlas (#759): how a figure was obtained is the
            // generators' business; it rides in albedo_src and prints in --solar-log.
            fmtRow(v, sizeof v, "%.3f", b.surface.bond_albedo);
            line("bond albedo", v);
        } else { line("bond albedo", "-"); }
        /* derivedBlackbody_K answers 0.0 for "cannot be derived", so this row has one
           dash to print rather than a guard of its own (#744: the guard is part of
           the law). The row is a global mean for an airless sphere, NOT a ground
           forecast -- "no air" is why Earth's 255 K sits under its authored 288 K. */
        const double bb = derivedBlackbody_K(flux, b.surface.bond_albedo);
        if(bb > 0.0) {
            fmtRow(v, sizeof v, "%.1f K", bb);
            line("black-body temp", v);
        } else { line("black-body temp", "-"); }
        /* #738: a banded giant's authored row is "Temperature at 1 bar", so the giant's
           rows say LEVEL and the difference says ARITHMETIC. Calling a giant's gap a
           "greenhouse" is a mechanism claim the data does not support (Jupiter
           radiates ~1.6x what it absorbs -- internal heat). */
        const bool giant = b.surface.bands;
        if(thermalAuthored(b.surface.temperature)) {
            fmtRow(v, sizeof v, "%.1f K (%.1f C)", b.surface.temperature,
                     celsiusOf(b.surface.temperature));
            line(giant ? "temp at 1 bar" : "surface temp", v);
            // The gap, not a paragraph: two rows readable against each other. Nothing
            // here MODELS this (#728 is parked on exactly that question), so the row
            // reports a difference instead of pretending a greenhouse exists.
            if(bb > 0.0) {
                fmtRow(v, sizeof v, "%+.1f K", b.surface.temperature - bb);
                line(giant ? "level - airless mean" : "greenhouse gap", v);
            } else { line(giant ? "level - airless mean" : "greenhouse gap", "-"); }
        } else {
            line(giant ? "temp at 1 bar" : "surface temp", "-");
            line(giant ? "level - airless mean" : "greenhouse gap", "-");
        }
        /* #724 rung C: the SWING this file authored, as the two ends a player can read
           against the source's own night/day pair. One knob and the anchor force both
           ends (groundtemp.h), so the row prints the knob and the pairing is checkable.
           A DERIVED anchor (the Moon) is a different claim from a stated one (#722).
           No authored swing dashes, NOT the anchor printed twice: a source that says
           nothing about night and day did not say they are equal (#726/#727). */
        const double airT = airDatum_K(b.surface.atmosphere);
        const GroundAnchorRung anchorRung = groundAnchorRung(b.surface.temperature, airT, bb);
        const double anchor = groundAnchor_K(b.surface.temperature, airT, bb);
        if(anchor > 0.0 && evenShareAuthored(b.surface.even_share)) {
            /* Values only (#759): the ends, the anchor and the knob live in the JSON;
               which rung priced the knob is provenance asserted by unit tests. No
               authored swing still dashes (#726/#727). */
            const double f = b.surface.even_share;
            fmtRow(v, sizeof v, "%.1f to %.1f K",
                     groundTemperature(anchor, f, 0.0),
                     groundTemperature(anchor, f, 1.0));
            line(giant ? "level swing" : "ground swing", v);
            /* #830: the third knob of the law, beside the swing it modifies. A body
               that authored a phase lag never paints its hot end, so the swing's law
               ends alone cannot say which number the world wears (#793). The angle is
               radians of PHASE as authored, then what it does: how far past its sun
               the hottest ground sits. Absence dashes; a stated 0.0 prints the zero
               it claims (#727). */
            if(lagTauAuthored(b.surface.lag_tau)) {
                const double sd = b.cal.solar_day_seconds;
                char dv[32];
                if(sd > 0.0) {
                    /* atan(tau) is the phase the ground carries, an UPPER bound on what
                       the map shows (polar-day lags exactly that much, day/night less) --
                       hence "up to". The day is the MEASURED mean solar day, never the
                       sidereal period (the trap that makes an author type 14 meaning
                       14:00, authored.h); the pricing pass refuses a lag where the
                       fallback applies, so it never reaches here. */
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
            /* #836: what the law LEAVES once the lag has spent part of the swing. A
               day/night row never reaches the law's ends -- the filter flattens them
               (peak-to-trough 0.74 of the forcing at tau 1, 0.17 at tau 2 pi).
               Prices ONE latitude (equator at equinox, widest row) rather than
               claiming the sphere; SEA LEVEL is said out loud because the map adds
               Surface::relief_K per pixel and this row does not. PRESENT ONLY WHERE
               A LAG IS ACTIVE. Sampling, not solving: 720 hour angles; 0.5 deg steps
               miss a smooth maximum by parts per 100,000 of the forcing. */
            /* The forcing pair this world's rows answer: 0.0/1.0 (the law's ends)
               unless a lag is active, then the sampled pair below. `ground swing`
               keeps 0.0/1.0 because #724/#735's identity closes on the law, not the
               weather. */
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
                /* The same box the map sweep asserts: a unit-mass filter of a forcing that
                   never exceeds 1 stays in [0,1]; outside it the closed form went wrong. */
                assert(ylo >= 0.0 && yhi <= 1.0 + 1e-9);
                fmtRow(v, sizeof v,
                         "%.1f to %.1f K (equinox at sea level; what the lag leaves of the "
                         "swing above)",
                         groundTemperature(anchor, f, ylo),
                         groundTemperature(anchor, f, yhi));
                line("ground at equator", v);
                /* #840: the summit row further down reads this pair too; the reason lives there. */
                worn_ylo = ylo;
                worn_yhi = yhi;
            }
            /* #793: where relief is live the anchor is a DATUM statement -- the ground
               at sea level, NOT the coldest ground the map paints. Where there is no
               height term the label stays plain: a parenthetical would claim a
               distinction the file has not drawn. */
            const bool relief_here = b.surface.reliefOn();
            /* #801: a computed figure announces itself. Most worlds fall past the air
               datum to the black-body rung, so the anchor carries groundAnchorSource's
               own words (a mean SOLVED from a stated range credits the range). What
               stays bare: a stated ground with no provenance string, or the air datum
               on it -- naming those costs width to say what the number already is. */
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
            /* The same law at the top of this world's relief: a TEMPERATURE pair, not a
               delta. The height is authoredPeak(), one height everywhere -- the corpus
               test prices the same peak. max_height is a 1.05x SHELL BOUND no point
               reaches (terrain.h). */
            if(relief_here) {
                const double peak = (double)b.surface.authoredPeak();
                const double off = b.surface.relief_K(peak);
                const bool lagged = lagTauActive(b.surface.lag_tau);
                char hv[32];
                /* #840: a lagged world does not wear the law's ends, so its summit takes
                   the WORN pair the equator row samples and shifts it by the height
                   term -- one star-independent term, so the span stays the sea-level
                   span. It names the epoch, not the latitude: authoredPeak() is one
                   height body-wide while the pair is the equator's (#835 is the
                   per-latitude question). Unlagged bodies are bit-identical to the old
                   arithmetic (worn pair is exactly 0.0/1.0). */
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
    // Both halves here: from the parent's centre, and above its mean sea level
    // (which is what ORBITAL's PeA/ApA show -- #405).
    const double surf = par->seaLevelRadius();
    line("periapsis", fmt_dist(a * (1.0 - e), v, sizeof v));
    line("periapsis alt", fmt_dist(a * (1.0 - e) - surf, v, sizeof v));
    if(e < 1.0) {
        line("apoapsis", fmt_dist(a * (1.0 + e), v, sizeof v));
        line("apoapsis alt", fmt_dist(a * (1.0 + e) - surf, v, sizeof v));
    }
    line("period", fmt_time(2.0 * std::numbers::pi / n, v, sizeof v));
    /* Plane tilt in three references: (ecl) is the SYSTEM plane, (parent) is what
       "incl_ref": "orbit" authors against, (eq.) is the parent's EQUATOR. For a moon
       of an inclined planet they differ. */
    const glm::dvec3 nrm = fr->orient * glm::dvec3(0.0, 1.0, 0.0);   // parent axes
    const double tilt_parent = acosUnit(fr->orient[1].y);
    // root_orient carries the whole parent chain, so this is the same normal in the system
    // frame -- and rails never spin their own frame, so it is constant in time.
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
    /* Node and periapsis longitude in the SYSTEM plane (the flight readout's Ecliptic
       reference). Dashed when undefined: an orbit IN the plane has no node, a
       near-circular one no periapsis direction. The authored node lives in the
       PARENT's plane, so it joins the list whenever it differs. */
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

/* A station row's dossier (#886): the AUTHORING read back -- epochPos/epochVel are
   what placement built and what tickPose propagates, so a row disagreeing with the
   flight readout or the map's ring (#872) means placement or pose is wrong, not this
   text. Altitudes above the host's mean sea level (#405). */
void stationDossier(const StaticBuilding &b, const TerrainBody &host,
                    std::vector<AtlasFact> &f) {
    char v[128];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    // No section header: a station has a handful of facts, and its --atlas-dump row
    // already opens the block with "station".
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
        /* The epoch state lives in the host's INERTIAL frame, whose +Y is its pole, so
           this is the authored "inc_deg" read back. */
        line("plane tilt (eq.)", fmt_deg(acosUnit(o.h_hat.y), v, sizeof v));
        line("attitude", b.attMode == buildingorbit::Mode::BodyFixed
                           ? "body-fixed (nadir)" : "sky-fixed");
        if(b.spinRate != 0.0) {
            line("spin period", fmt_time(std::numbers::pi * 2.0 / std::fabs(b.spinRate),
                                         v, sizeof v));
        }
    } else {
        /* A balloon platform: no conic, and the air branch never sets attMode -- the
           deck rides the ENU basis (buildingair.h), so attitude/spin stay orbital. */
        line("altitude", fmt_dist(b.airR - host.seaLevelRadius(), v, sizeof v));
        line("latitude", fmt_deg(b.airLat, v, sizeof v));
        line("rides wind", fmt_speed(b.airEast, v, sizeof v));
        line("deck heading", fmt_deg(b.airHeading, v, sizeof v));
    }
    // The SoI bubble a ship comes to rest inside (#850) -- why the deck is landable.
    line("bubble", b.frame != nullptr ? fmt_dist(b.frame->soi, v, sizeof v) : "-");
    if(b.hasFlag("VAB_LAUNCH_PAD")) { line("launch pad", "yes"); }
}

/* A ground site's dossier (#1294): where the strip is, which way it points, what the
   wind pays across it. The bearing is the DERIVED one (buildings.h:stripWind), not the
   authored heading_deg -- that field is a spin about local up, not a compass reading
   (#1279); the derived number IS the hdg= the RUNWAY spawn branch stands a hull at.
   Absences dash rather than print 0.0 (#568): "a measurement of nothing" is how a
   player picks a strip across the wind and loses a wheel (#1290). */
void siteDossier(const StaticBuilding &b, const TerrainBody &host,
                 std::vector<AtlasFact> &f) {
    char v[128];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    line("about", host.name.c_str());
    /* The placed site carries its up direction, not a lat/lon (terrain.h), so the row
       inverts it through the same equirect law the Surface Map bakes pixels with --
       the number and the pixel cannot come apart. */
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
    // One decimal: the row is compared against [surfinfo]'s hdg=, which prints %.3f.
    if(sw.strip) { snprintf(v, sizeof v, "%.1f deg", sw.bearing_deg); }
    else { snprintf(v, sizeof v, "-"); }
    line("strip bearing", v);
    if(!sw.wind_valid) {
        line("wind along deck", "-");
        line("wind across deck", "-");
        return;
    }
    /* Spelled out, not signed: +across blows toward a pilot facing down the deck, so
       it reaches them from their LEFT -- the reading of [grndlog]'s arm= (#1290). */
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

// Walk the frame tree from `b`, one row per body plus one per station under it.
// A body's inertial frame has TWO kinds of children: its OWN spin frame (skipping
// that is what keeps this from recursing forever) and orbiting bodies' frames.
// `seen` guards a cyclic orbit pair (#129); `f` (#1334) decides which row CLASSES
// get built, and the window and --atlas-dump share one answer.
void atlasWalk(const System &sys, const TerrainBody *b, int depth,
               const AtlasFilter &f,
               const std::map<std::string, std::set<AtlasSlot>> &covered,
               size_t total, std::vector<AtlasRow> &out,
               std::set<const TerrainBody *> &seen) {
    if(!seen.insert(b).second) { return; }   // already shown: stop the cycle
    AtlasRow r;
    r.rawName = b->name;   // the plain name, for the detail-pane selection key
    r.title = b->name;
    std::string name;
    name.append((size_t)depth * kAtlasIndent, ' ');
    name += b->name;
    if(sys.home == b) { name += "  (home)"; }

    /* #886: the stations the player is looking for -- the SAME set the map marks
       (collectMapStations, #872). #1294 adds the buildings standing ON the body as
       `site` rows, so the set-equality against --mapbldg still holds. */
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
    // The ticket's "(S)": a body worth flying to has something in its sky.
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
    /* #1329: the body's dossier lists its strips, worst across first, so "which of
       these could I take off from today" needs no clicking. stripWind is recomputed
       here rather than carried, which keeps the pair identical to the site row's by
       construction; runs once per scene entry, not per frame. */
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
    // Stations first: a body can have two of them and thirty-four strips, and the short
    // interesting set should not be scattered through the long one.
    for(AtlasRow &s : subs) { out.push_back(std::move(s)); }
    for(AtlasRow &s : grounds) { out.push_back(std::move(s)); }

    if(b->frame == nullptr) { return; }
    for(const Frame *child : b->frame->children) {
        if(child == nullptr || child->body == nullptr) { continue; }
        if(child->rotating) { continue; }   // b's own spin frame, not a moon
        /* #1334: "moons" is the authored class, not a guess from depth -- hiding moons
           must not hide the home planet. A hidden moon takes its own moons with it. */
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

    // Covered study-slots per body: recovered findings only, per family+situation.
    // BIOMES are NOT separate slots (that needs the heavy phase's max height), so a
    // biome-rich body reads LOWER than its true fraction -- the % is a floor.
    std::map<std::string, std::set<AtlasSlot>> covered;
    for(const Experiment &e : g.science.recovered) {
        if(defFor(e.type) == nullptr) { continue; }   // unknown family: skip
        covered[e.body].emplace(AtlasSlot{ e.type, (int)e.situation });
    }
    const size_t total = atlasTotalSlots();

    std::set<const TerrainBody *> seen;   // cycle guard (#129)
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
        /* Self-heal: rebuild if the career log changed since the rows were built, or if
           the Show: filter moved (#1334). A click lands on the NEXT frame -- the list
           below is drawn from the cache the frame started with -- while the checkbox
           itself already shows the new tick, so nothing reads stale to a player. */
        if(g.atlasRowsVersion != g.science.version ||
           !(g.atlasRowsFilter == g.atlasFilter)) {
            buildAtlasRows(g);
        }
        if(g.atlasRows.empty()) {
            ImGui::TextDisabled("No bodies in this system.");
            return;
        }

        // Selection = a body name or a station's building id (a string, not an index,
        // so it survives the rows being rebuilt). Default home, else first body.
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

        /* The Δ, × and — render in the bundled DejaVuSansMono; a --font override
           lacking them shows tofu. #1334: the four checkboxes write g.atlasFilter,
           the same state --atlas-hide seeds and --atlas-dump reads. */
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

        // Tree list on the left (narrow 1/3), dossier on the right. Two side-by-side children
        // rather than a table -- a table cell cannot fill the height.
        const float availW = ImGui::GetContentRegionAvail().x;
        const float listW =
            std::min(ImGui::GetFontSize() * 16.0f, availW * 0.30f);
        ImGui::BeginChild("##atlasList", ImVec2(listW, 0.0f), false);
        for(const AtlasRow &r : g.atlasRows) {
            const bool sel = (r.rawName == selected);
            // A station row wears the map's cyan (#872), so the dot the player saw on the
            // Orbital Map and the name in this tree read as the same thing.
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
                /* A station (and a ground site, #1294) has no tier, no approach Δv
                   and no slots: three dashes would pretend to be measurements. */
                if(!row->station && !row->site) {
                    // research weight (the exact × is a tooltip on the word)
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted("research weight");
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted(row->valueWord.c_str());
                    ImGui::SetItemTooltip("×%.1f of home", row->valueExact);
                    // approach Δv (0 = home / the star: no approach)
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextUnformatted("approach Δv");
                    ImGui::TableNextColumn();
                    if(row->dv <= 0) { ImGui::TextDisabled("\xe2\x80\x94"); }  // "—"
                    else { ImGui::Text("%ld m/s", row->dv); }
                    // science found (% of the body's study-situations covered)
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

/* --atlas-dump MS: every Atlas row (tree order + dossier) to stdout, for reading the
   system in a terminal and for e2e to pin. Prints the SAME pre-built strings the window
   draws. */
void dumpAtlas(Game &g) {
    buildAtlasRows(g);
    /* #1334: name what is NOT in this dump, only when a class is hidden: a default
       dump stays byte-for-byte what the cases pin, and a filtered one can never be
       read as "this system has no strips". */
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
            /* One station per row (#886), indented under its body, id/kind in
               --mapbldg's words (#872). The display name is quoted: it holds spaces. */
            printf("[atlas]   station id=%s kind=%s name=\"%s\"\n",
                   r.rawName.c_str(), r.stationKind.c_str(), r.title.c_str());
        } else if(r.site) {
            /* A ground site (#1294), in siteRowLabel's words (#1282). Deliberately
               NOT "station": #886's case holds station rows equal to the map's marks.
               `id` is what find_launch_site resolves; `name` is what the player reads. */
            printf("[atlas]   site id=%s kind=%s name=\"%s\"\n",
                   r.rawName.c_str(), r.stationKind.c_str(), r.title.c_str());
        } else {
            printf("[atlas] %s weight=%s approach_dv=%ld discovered=%d%%",
                   r.rawName.c_str(), r.valueWord.c_str(), r.dv, r.discovered);
            /* The "(S)" the window draws, in a face a test can read. Omitted at zero. */
            if(r.stations > 0) { printf(" stations=%d", r.stations); }
            // The count of strips and pads under the body, same rule (#1294).
            if(r.sites > 0) { printf(" sites=%d", r.sites); }
            printf("\n");
        }
        // A station's facts sit one rung deeper, the way its row does in the tree.
        const char *ind = (r.station || r.site) ? "    " : "  ";
        for(const AtlasFact &fa : r.facts) {
            if(fa.header) { printf("[atlas] %s[%s]\n", ind, fa.label.c_str()); }
            // 26 wide: the longest label is "ground anchor (sea level)" (#793); the
            // column is a column -- bump it, do not shorten the label.
            else { printf("[atlas] %s%-26s %s\n", ind, fa.label.c_str(),
                                            fa.value.c_str()); }
        }
    }
    fflush(stdout);
}

/* The #872 half of --map-dump: what the map windows mark and whether one marked it
   THIS frame -- the only face a case can pin. Rows carry the mark's pos AND the
   placement anchor: on a circular orbit a radius check cannot tell a live marker
   from one frozen at placement, the distance between these can. */
static void dumpMapStations(Game &g, TerrainBody *focus) {
    /* An equal frame means a window marked these in the frame that just finished;
       drawn=-1 says none did -- the difference between "the maths would mark" and
       "the map marks". Sim time cannot answer: acceleration burns sim per frame. */
    const bool fresh = g.map.station_marks_frame == ImGui::GetFrameCount()
                    && g.map.station_marks_focus == focus;
    const int drawn = fresh ? g.map.station_marks : -1;
    for(const MapStationMark &s : collectMapStations(focus)) {
        /* An orbital building's epoch state IS its placement anchor and never moves,
           so printing it next to pos says whether the mark rides the driven pose. An
           air platform has no such anchor: (0,0,0) there would be a lie. */
        char anc[64] = "none";
        if(s.b->orbital) {
            Frame *ef = s.b->poseFrame();
            if(ef) {
                const glm::dvec3 a = ef->GetOrientRelTo(focus->frame) * s.b->epochPos
                                   + ef->GetPositionRelTo(focus->frame);
                snprintf(anc, sizeof anc, "%.0f,%.0f,%.0f", a.x, a.y, a.z);
            }
        }
        printf("[mapbldg] t=%.1fs focus=%s id=%s kind=%s r=%.0f pts=%zu peri_r=%.0f "
               "gate_r=%.0f pos=%.0f,%.0f,%.0f anchor=%s drawn=%d\n",
               g.time, focus->name.c_str(), s.b->id.c_str(),
               s.b->orbital ? "orbit" : "air",       // the collector admits only these
               glm::length(s.pos),
               s.conic ? s.conic->size() : (size_t)0, s.peri_r, s.gate_r,
               s.pos.x, s.pos.y, s.pos.z, anc, drawn);
    }
}

/* --map-dump MS: the basis each map plane slot produces for the active ship. The map is
   pure drawing, so a flipped e2 is invisible to every check but an eyeball (#181). */
void dumpMapBasis(Game &g) {
    Vehicle *ship = g.ship;
    /* Stations first, through the same focus rule both map windows use: the Tracking
       Station marks a station with no ship flying. */
    dumpMapStations(g, ship ? ship->m_parent : g.home);
    if(!ship || !ship->m_parent || !ship->m_parent->frame) {
        // Say so: a silent no-op reads as "the map has no basis to report".
        printf("[mapdump] no active ship, nothing to dump\n");
        fflush(stdout);
        return;
    }
    Frame *focus_frame = ship->m_parent->frame;
    /* The target slot exists only while a transfer target is picked: printing the
       ecliptic fallback under a "tgt" label is the lie uiRefPlane refuses. */
    static const int kSlots[] = { kRefEquator, kRefEcliptic, kRefOrbit,
                                  kRefTarget };
    glm::dvec3 target_hat(0.0);
    const bool target_ok = g.xferPlanner.targetPlaneNormal(focus_frame,
                                                           target_hat);
    for(const int slot : kSlots) {
        if(slot == kRefTarget && !target_ok) { continue; }
        glm::dvec3 plane_n, plane_x;
        mapPlaneBasis(focus_frame, g.hud.view.orbit_pos, g.hud.view.orbit_vel, true,
                      slot, target_hat, plane_n, plane_x);
        OrbitMap m;
        m.setPlane(plane_n, plane_x);
        /* A prograde body at +e1 moves along n x e1, which must read -e2 on
           screen in every slot (#181). +1 here means that slot draws the sweep
           the other way from the others. */
        const double sweep = glm::dot(glm::cross(m.n, m.e1), m.e2);
        /* AN/DN markers for this slot (orbitNodePoints), "-" when the slot has no
           crossing -- the Orbital slot always: an orbit does not cross its own plane.
           Pinning which slots get markers catches a wrong plane; every slot's
           picture still looks plausible. */
        glm::dvec3 an(0.0), dn(0.0);
        const int nodes = orbitNodePoints(g.hud.view.o, m.n, g.hud.view.mu, an, dn);
        char an_s[64] = "-", dn_s[64] = "-";
        if(nodes & kNodeAn) {
            snprintf(an_s, sizeof an_s, "(%.0f,%.0f,%.0f)", an.x, an.y, an.z);
        }
        if(nodes & kNodeDn) {
            snprintf(dn_s, sizeof dn_s, "(%.0f,%.0f,%.0f)", dn.x, dn.y, dn.z);
        }
        // Sim time, like [orbitlog] / [orbinfo], so a CHECK filtering on t= means the same
        // instant.
        printf("[mapdump] t=%.1fs slot=%s n=(%.6f,%.6f,%.6f) e1=(%.6f,%.6f,%.6f) "
               "e2=(%.6f,%.6f,%.6f) sweep=%+d an=%s dn=%s\n",
               g.time, refPlaneName(slot),
               m.n.x, m.n.y, m.n.z, m.e1.x, m.e1.y, m.e1.z,
               m.e2.x, m.e2.y, m.e2.z, sweep > 0.0 ? 1 : -1, an_s, dn_s);
    }
    fflush(stdout);
}

// ---- Staff Lounge ---------------------------------------------------------
// The roster (crew.h) with where the world currently has each person. Assignment,
// hiring and firing will grow here; the lookup below is what they will move.
static bool staffWhereIs(const Game &g, uint64_t id, char *out, size_t n) {
    for(Vehicle *v : g.vehicles) {
        if(v->isEva()) {
            if(static_cast<Kerbal *>(v)->profileId() != id) { continue; }
            if(v->m_parent != nullptr) {
                snprintf(out, n, "On EVA (%s)", v->m_parent->name.c_str());
            } else {
                snprintf(out, n, "On EVA");
            }
            return true;
        }
        for(Part *cap : v->parts) {
            for(Part *suit : cap->seats) {
                if(suit == nullptr || suit->kerbal == nullptr
                   || suit->kerbal->id != id) { continue; }
                if(v->m_parent != nullptr) {
                    snprintf(out, n, "Aboard %s (%s)", v->displayName().c_str(),
                             v->m_parent->name.c_str());
                } else {
                    snprintf(out, n, "Aboard %s", v->displayName().c_str());
                }
                return true;
            }
        }
    }
    // Unassigned people stand in a building's pool (StaticBuilding::crew); the
    // pad is the only one today, but the scan is per-building already.
    for(TerrainBody *b : g.sys.bodies) {
        for(StaticBuilding *site : b->pads) {
            for(Part *suit : site->crew) {
                if(suit == nullptr || suit->kerbal == nullptr
                   || suit->kerbal->id != id) { continue; }
                snprintf(out, n, "At %s", site->display_name.c_str());
                return true;
            }
        }
    }
    // Death does not return a suit (crew.h), so a roster member can simply be absent.
    snprintf(out, n, "Missing");
    return false;
}

void drawStaffLounge(Game &g) {
    drawWin(g, W_StaffLounge, [&] {
        // Back to the hub (the frame below); Esc does the same (popKeyActions).
        if(ImGui::Button("Back to Space Center")) {
            popScene(g);
        }
        ImGui::Separator();
        ImGui::Text("Staff: %d", (int)g.roster.profiles.size());
        ImGui::TextDisabled("Where each staff member is right now.");
        ImGui::Separator();
        if(g.roster.profiles.empty()) {
            ImGui::TextDisabled("No staff in the roster.");
            return;
        }
        if(ImGui::BeginTable("##staffRoster", 3,
                             ImGuiTableFlags_RowBg
                             | ImGuiTableFlags_BordersInnerV)) {
            /* The staff column is the bare-name width plus exactly what the dot
               below costs, so the two cannot drift apart. */
            const float dotr = ImGui::GetFontSize() * 0.28f;
            ImGui::TableSetupColumn("staff", ImGuiTableColumnFlags_WidthFixed,
                                    ImGui::GetFontSize() * 9.0f + dotr * 2.6f);
            ImGui::TableSetupColumn("P/S/E", ImGuiTableColumnFlags_WidthFixed,
                                    ImGui::GetFontSize() * 4.5f);
            ImGui::TableSetupColumn("location",
                                    ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableHeadersRow();
            for(const KerbalProfile &p : g.roster.profiles) {
                char where[160];
                const bool here = staffWhereIs(g, p.id, where, sizeof where);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                /* A dot in this kerbal's own colour: the suit's texture is one flat
                   green, and only a walking kerbal is drawn, so this row is where the
                   cast is legible as people. */
                const ImVec2 cell = ImGui::GetCursorScreenPos();
                shadeDot(ImGui::GetWindowDrawList(),
                         ImVec2(cell.x + dotr,
                                cell.y + ImGui::GetTextLineHeight() * 0.5f),
                         dotr, p.complexion());
                ImGui::Dummy(ImVec2(dotr * 2.6f, 0.0f));
                ImGui::SameLine(0.0f, 0.0f);
                ImGui::TextUnformatted(p.name.c_str());
                ImGui::TableNextColumn();
                ImGui::Text("%d/%d/%d", p.skill[SkillPiloting],
                            p.skill[SkillScience],
                            p.skill[SkillEngineering]);
                ImGui::TableNextColumn();
                if(here) { ImGui::TextUnformatted(where); }
                else { ImGui::TextDisabled("%s", where); }
            }
            ImGui::EndTable();
        }
        ImGui::Separator();
        ImGui::TextDisabled("P/S/E: piloting / science / engineering");
    });
}

/* --staff-dump MS: the Staff Lounge's rows to stdout. The same resolver fills
   the window, so the terminal and the window cannot disagree. */
void dumpStaff(Game &g) {
    printf("[staff] roster=%zu\n", g.roster.profiles.size());
    for(const KerbalProfile &p : g.roster.profiles) {
        char where[160];
        staffWhereIs(g, p.id, where, sizeof where);
        /* The same fully lit shade byte the Staff Lounge's dot is filled with;
           appended after `where` so the suite's per-row EXPECTs keep matching. */
        const glm::vec3 c = p.complexion();
        printf("[staff] %s skills=%d/%d/%d where=%s shade=%02x%02x%02x\n",
               p.name.c_str(),
               p.skill[SkillPiloting], p.skill[SkillScience],
               p.skill[SkillEngineering], where,
               shade8(c.r), shade8(c.g), shade8(c.b));
    }
    fflush(stdout);
}

/* --stage-dump (#1009): the staging tree as text -- one [stagetree] line per part
   with its label and what a press would DO to it (the `responds=` column is what
   makes a mis-staged build legible), then a summary and the ordering verdict (#1010).
   Two sources behind one format: the VAB build (what an edit did) wins when it holds
   parts, else the active hull (what a shipped file says); every dump names which it
   read. `BuildShip::parts` is construction order, so a parent precedes its children.
   Neither pass goes through a ShipDef: its parts array carries fuel-link pseudo-parts
   that would print as phantom rows. */
void dumpStageTree(Game &g) {
    unsigned lo = 0u, hi = 0u, nParts = 0u, nInert = 0u;
    BuildShip hullView;                 // the active hull, as the checker reads it
    const BuildShip *checkSrc = nullptr;
    auto note = [&](int stage) {
        const unsigned s = (unsigned)(stage < 1 ? 1 : stage);
        if(nParts == 0u || s < lo) { lo = s; }
        if(nParts == 0u || s > hi) { hi = s; }
        nParts++;
    };

    if(!g.vab.build.parts.empty()) {
        const BuildShip &b = g.vab.build;
        checkSrc = &b;
        printf("[stagetree] src=vab hull=%s parts=%zu\n",
               b.name.c_str(), b.parts.size());
        for(size_t i = 0; i < b.parts.size(); i++) {
            const BuildPart &p = b.parts[i];
            const unsigned roles = stageRoles(p.def);
            if(roles == 0u) { nInert++; }
            note(p.stage);
            const char *pid = (p.parent >= 0 && (size_t)p.parent < b.parts.size())
                              ? b.parts[(size_t)p.parent].id.c_str() : "-";
            printf("[stagetree] %zu %s def=%s parent=%s stage=%d responds=%s\n",
                   i, p.id.c_str(), p.def != nullptr ? p.def->name.c_str() : "?",
                   pid, p.stage, stageRoleName(roles));
        }
    } else if(g.ship != nullptr) {
        Vehicle &v = *g.ship;   // not const: activeStage()/numStages() are not qualified
        printf("[stagetree] src=hull hull=%s parts=%zu stage=%d/%d\n",
               v.displayName().c_str(), v.parts.size(), v.activeStage(),
               v.numStages());
        for(size_t i = 0; i < v.parts.size(); i++) {
            const Part *p = v.parts[i];
            const unsigned roles = stageRoles(p->def);
            if(roles == 0u) { nInert++; }
            note(p->stage);
            printf("[stagetree] %zu %s def=%s parent=%s stage=%d responds=%s\n",
                   i, p->id.c_str(), p->def != nullptr ? p->def->name.c_str() : "?",
                   p->parent != nullptr ? p->parent->id.c_str() : "-",
                   p->stage, stageRoleName(roles));
        }
        /* A BuildShip view of the hull so the checker runs on the live ship too.
           Reads def, parent and stage only -- the three stageSnapshot() feeds the
           staging plan -- and parts is parent-before-child. */
        std::map<const Part *, int> idx;
        for(size_t i = 0; i < v.parts.size(); i++) { idx[v.parts[i]] = (int)i; }
        hullView.parts.clear();
        for(const Part *p : v.parts) {
            BuildPart bp;
            bp.def = p->def;
            bp.id = p->id;
            bp.stage = p->stage;
            auto it = p->parent != nullptr ? idx.find(p->parent) : idx.end();
            bp.parent = it != idx.end() ? it->second : -1;
            hullView.parts.push_back(bp);
        }
        checkSrc = &hullView;
    } else {
        printf("[stagetree] src=none -- the VAB holds nothing and no hull is active\n");
        fflush(stdout);
        return;
    }

    /* The press count the labels imply: the counter starts at the highest label and
       steps down one per press, so a stray 9 on a 1..2 ship is EIGHT presses --
       seven doing nothing (#1015). "inert_parts", not "silent": the checker below
       uses silent for LABELS no press can act on; this counts PARTS that answer to
       nothing. Two names, because two witnesses. */
    printf("[stagetree] labels=%u..%u presses=%u inert_parts=%u/%u\n",
           lo, hi, hi > lo ? hi - lo : 0u, nInert, nParts);

    /* The ordering verdict (#1010): same prefix so one witness covers both. */
    if(checkSrc != nullptr) {
        std::vector<std::string> warns;
        validateStaging(*checkSrc, warns);
        for(const std::string &w : warns) { printf("[stagetree] %s\n", w.c_str()); }
    }
    fflush(stdout);
}


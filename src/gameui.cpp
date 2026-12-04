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

/* The part card's physical lines, shared by flight's part windows and the VAB's:
   how big it is and what it does (a wheel, a jet, a rocket). Mass and contents
   stay with each caller -- flight reads the live Part (crew, burned fuel), the
   VAB reads the def plus the fill the ship launches with. */
static void drawPartPhysique(const PartDef &def) {
    /* uiText for the whole card (#333): these are the numbers a part is chosen
       with, and a Text row is invisible to --ui-list, so deleting one of them
       left the suite green -- the mutation was tried while writing case 306,
       which had to pin the "[vab] part window" stdout line instead. */
    uiText("Size: %.1fm dia x %.1fm", def.radius * 2.0, def.height);
    if(def.torque > 0.0) {
        /* The rating is PER DRUM and the housing says how many it holds (#593).
           Quoting one number would make a triad and a future roll-only drum look
           identical in the same window where the Vessel page shows them differing
           per axis. */
        uiText("Torque: %.0fN m%s (reaction wheel)", def.torque,
               def.wheel_axes == 3 ? " per drum x3" : "");
    }
    if(def.jet) {
        uiText("Jet: %.0fN static in 1.225 kg/m3 air, air-breathing"
               " (%.2fkg/s jet fuel there, intake %.2fm^2, %.0fm/s exhaust)",
               def.jet_fan_thrust, def.propellant_rate[(int)ResourceType::JetFuel],
               def.jet_intake_area, def.exhaust_velocity);
        /* #1207, the two facts a jet is chosen on that the line above hides. The MOUTH
           is what the single-stream law meters the burn against, so a builder should see
           how big a hole it is in the part's own frontal disc: the shipped 2 m jet
           swallows through 11% of the disc it presents to the air, which is why its
           105 kN costs a hull 0.35 m2 ofCd the moment that bill is charged. And the
           WALL: past exhaust_velocity the engine makes nothing at all -- the stream
           cannot overtake the hull it is being pushed out of -- so a part rated 700 m/s
           is not a 700 m/s jet in cruise, it is a jet that dies there. Before #1206 the
           old two-stream law kept thrusting past the authored nozzle, so the number was
           decoration; now it is the envelope. */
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
    /* Electrical (#644): what this part costs the pool, in the terms the flight balance
       already prints. The figures existed before only for the sim and for the debug
       overlay (the Systems window since #649), so mass, fuel, thrust and drag were on the
       card a part is chosen with while the watts that decide whether a hull keeps its
       instruments and its steering
       were not -- a hull that cannot pay for itself was a surprise you got in flight.
       The wheel row is the HOUSING's package figure (#593), stated as the peak it is:
       since #648 the housing bills what its drums DELIVER, so this is the most it bills
       (one drum working to its limit), not a standing charge. A command pod shows it too,
       because the rule is the torque and not the part type (#596).
       uiText, so the harness can pin what the player is shown (#601). */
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
// One knob for both map windows; the live look is what sets it. Halfway between the
// first #22 attempt and the #11 the user asked for: at #11 a 1 px antialiased line is
// at the perceptibility floor, and at #22 the map still read as a thicket.
static constexpr float kMinorQuiet = 0.090f;

// On-screen radius (px) at which a body stops being a dot that a name can read across
// and becomes a shape the name would disappear into. Glyph height is ~12 px, so a disc
// this wide can hide a whole word; below it the worst a dot costs a name is a few px of
// one glyph, which is why small dots only block the names that do not outrank them.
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

// Map text is COLLECTED and drawn after every line in the window, because the rails
// are submitted in body order: without this, body N+1's rail paints across body N's
// name, and the ship's own orbit and the transfer leg land on top of every name in
// the system. Text is copied into the arena because the flush happens long after the
// call -- the transfer label is a stack buffer in an inner scope. (Body and vessel
// names outlive the frame, but one rule for every label is cheaper than checking which
// is which.)
//
// And only one name may sit on a patch of map: placeMapLabels() claims space in
// priority order and drops the rest. Without that, the 670-body corpus prints ~440
// names on top of each other at a planning zoom (#808). kMaxMapLabels is the other
// half: overlap rejection alone still leaves a big window room for the whole
// catalogue, which is the pile itself, so the count is capped too -- and because the
// sweep runs in priority order the cap costs the least important names first.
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
        // Item::off is uint16_t: drop the name rather than wrap it into another one.
        // In practice ~7,000 labels would be needed and the corpus ships 670.
        if(arena.size() + len + 1 > 0xFFFFu) { return; }
        const uint16_t off = (uint16_t)arena.size();
        arena.insert(arena.end(), text, text + len + 1);   // the NUL travels too
        items.push_back({{dot, ImGui::CalcTextSize(text), r_px, prio}, col, off});
    }
    // A marker that is not itself a label candidate. `prio` is the tier it belongs to:
    // a name may cross a marker only when it outranks that marker (LabelGrid::freeBox),
    // and tier 0 blocks every name on the map -- for the solid shapes text would vanish
    // into, not the dots it can read across. No default: every call site says which.
    void block(const ImVec2 &dot, float r_px, unsigned char prio) {
        blocked.push_back({ dot, ImVec2(0.0f, 0.0f), r_px, prio });
    }
    void disc(const ImVec2 &at, float r_px, ImU32 col) {
        discs.push_back({ at, r_px, col });
    }
    // Call this where the window's LINES end: every disc queued up to there lands as
    // one solid layer, under the markers and names drawn after it. flush() asserts the
    // queue is empty, so a missing call cannot quietly paint a disc over a ship marker.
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
        // Scratch for the placed names: this runs once per drawn frame per map
        // window, and a fresh return vector was part of the 3 allocations a frame
        // cost (#964). Sharing one across the two map windows is safe the same way
        // LabelGrid's is -- they draw in turn on one thread, and the loop below
        // consumes this before flush() returns.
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
// 8 px across: the same width as the dot and ring glyphs (r = 4). It also buys back the
// row a longer word costs -- see legendItemW.
static constexpr float kLegSwatchPx = 8.0f;
// Draw order. The colours live with the window palette, resolved by index below, so
// the row width (which decides wrapping) and the drawing cannot drift apart.
// At the default 480 px window (464 px of content region, font 14) this set draws 393 px
// (#885: the station entry that buildings added put AN/DN on a second line at 534). Words
// are singular where the map shows one of each kind, so the row keeps the project's own
// vocabulary for the rest: "apsides" is what --ascent-log and the CLI help already say.
// There is no entry for the faint asteroid/comet rails (col_minor): it is the SAME rail as
// "body" at a lower prominence tier, and its colour is defined as one small offset off
// whichever canvas the window draws on (#17 on black, #D9 on the light style), so a chip of
// it is unreadable by construction -- brightening the chip to make it legible would describe
// a line the map never draws. The pre-existing worry was that faint gray reads as a
// rendering bug; "body" now covers what it is. One known gap: "body" swatches col_child,
// which is what a catalogue body's rail and disc use, while the FOCUS body's disc is drawn
// in ink -- tracked as #911.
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
// window clips them -- so the legend's width has to be known before drawing: the map
// reserves exactly the rows the legend needs. An unmeasured row loses AN/DN at font
// size 17 or DPI scale ~1.1.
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
// what makes the cache hit), then rotated/translated into the focus's frame.
// LOD skips parents under 10 px SoI and orbits whose apoapsis disc misses the view.
// `col_minor` draws asteroid and comet rails only: see the note in the loop.
// Labels go to `labels` rather than straight to the draw list: the caller flushes them
// after the ship's orbit and the transfer leg, so nothing draws over a name.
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
            // Held back with the other body discs: the sun is solid, so the 670 rails
            // that cross it must go under it, not across it.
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
    /* Asteroid and comet rails are BACKGROUND, so they draw a shade closer to the
       canvas than the planets. This matters out of proportion for the near-parabolic
       comets: the cull above is a disc of radius APOAPSIS, so a 410 AU ellipse can
       never miss the view and C/1811 F1 draws a full near-radial needle across a 2 AU
       transfer map, at i 105 deg where nothing else the player follows lives. The dots,
       rings and labels stay put -- a body you can fly to should still be findable --
       and the body the transfer plan is pointed at keeps the bright line.
       The faint rails also go DOWN FIRST: where a quiet needle crosses a planet's
       rail the two lines are the same width, so last-drawn faint lines read as gaps
       in the planet's orbit. Order fixes that without dimming either. */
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
        // A dot blocks only the names that do not outrank it (its own tier above). A
        // shape this big is not a dot: ink-on-grey text across it is unreadable, so it
        // blocks every name. At planning zooms every body is a floored 3-5 px dot, so
        // this only bites on the close views that have room to spare anyway.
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

/* The stations a map should mark: the DRIVEN buildings (orbital platforms, air
   platforms) around the body the map is centred on (#872). The Surface Map pins sites
   by lat/lon and refuses these two kinds, because a driven building has no fixed
   place on the ground -- so this is where they belong.
   One collector answers both map windows AND the --map-dump row, so what a case pins
   and what the player sees cannot drift.
   An orbital station's epoch state (terrain.h) is fixed at placement and lives in the
   body's inertial node, which is the frame these maps project: the conic is the same
   64-point sample forever, so orbit_caches hits from the second frame onward. That is
   the body rails' caching, with one difference worth naming: the rails sample in the
   conic's own frame and lift the POINTS, while this lifts the STATE and samples in map
   space -- the two are the same picture only because for a pad of the focus body that
   lift is the identity, which is the invariant the sample guard below checks.
   An air platform is held up by the atmosphere and drifts with the wind, so there is no
   conic to draw: marker and name only.
   The buffer is reused between calls, so the reference is only good until the next
   call -- all three callers use it inside one loop. */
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
        /* orbMu because it is the mu tickPose integrates the pose with. It is the
           focus's mu today -- a pad's orbMu comes from the body that owns the pad --
           so this only says the ring and the pose cannot be divided between two
           bodies if that ever stops being true. */
        if(b->orbital && b->orbMu > 0.0) {
            /* The pad's poseFrame IS the focus's inertial node by construction (the
               pad hangs off this body, and poseFrame() asks that body), so the state
               lift to the map frame is a rotation with no transport term -- and this
               cannot be false today. It is checked rather than asserted because it
               sits on a per-frame draw path that has no NDEBUG build (Makefile:46):
               losing one ring beats aborting mid-pan. A driven building's own FRAME
               could not be the source anyway (frame.cpp skips the Kepler branch for
               those), and if the check ever did fail, --map-dump would show the row
               with kind=orbit pts=0, which no shipped station case accepts. */
            if(ef == focus->frame->getNonRotFrame()) {
                const glm::dvec3 epos = ef->GetOrientRelTo(focus->frame) * b->epochPos
                                      + ef->GetPositionRelTo(focus->frame);
                const glm::dvec3 evel = ef->GetOrientRelTo(focus->frame) * b->epochVel;
                OrbitSampleCache &cache = orbit_caches[(const void *)b];
                m.conic = &cache.sample(epos, evel, b->orbMu, 64);
                if(!m.conic->empty()) { m.peri_r = glm::length((*m.conic)[0]); }
                /* Gate on the widest radius the ring has, not on where the mark sits
                   this instant: an eccentric station's ring is apoapsis wide even at
                   periapsis, and buildingorbit.h promises authored eccentric elements
                   work, so an r-based gate would blink its ring and name off at a
                   zoom where the ring is plainly on screen. */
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
        /* One size gate for the ring AND the dot. A 400 km ring is only a ring once it
           is a few pixels across; at a system-wide zoom the same 64 points smear a
           hairline over the body's disc -- and an ungated 3 px dot lands inside the
           focus disc, whose label pass then drops its name, leaving unexplained cyan
           specks on the planet. */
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
    /* Counted per frame for --map-dump, which prints it so a case can pin that a map
       WINDOW marks stations: delete both drawMapStations calls and no window stamps
       anything, so the dump's rows say drawn=-1. It counts what passed the size gate,
       NOT what fit the viewport -- pan and window size are the player's, and a case
       that reddens when a font gets bigger pins nothing about the feature. */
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
    /* One label per cell, and the cells are ##tc0..##tc3: four combos in one
       frame all called "##series". A bare --ui-click "##series" is therefore
       ambiguous by construction and the harness says so; a case has to name the
       window it means. */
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

/* g.hud.view is the state pass's snapshot of the ship that pass saw. The imgui pass
   can switch the active ship mid-pass, so later windows read another ship's
   snapshot -- or none at all, whose zeros sent the HUD along
   glm::normalize(pos) = NaN (#235). Re-take on a stamp mismatch. */
static void syncShipView(Game &g) {
    if(g.ship != nullptr && g.hud.view.ship != g.ship) { updateShipView(g); }
}

/* The rough price of an ascent (#615's cheap half): the orbital speed the ask
   ends up owing, plus what this profile spends getting there. Measured with the
   law's own profile on Moho -- a 100 km ask delivers 1145 m/s (dv-log) and ends
   in an orbit that owes 694 m/s, so the losses are 1.65x the orbital speed -- and
   the factor rounds that up so the line refuses ships that plainly cannot pay,
   not ships that might just make it. Two things it is NOT: it is not the whole
   bill (the climb is missing, which is why the losses term is so big), and it is
   not a ceiling -- it SHRINKS as the ask grows, so the SoI guard in the window
   is what stops an absurd ask reading as affordable. A ship over the line can
   still miss the shape (#611); one under it cannot get there at all, and today
   it finds that out only by coasting for ever (#615). It is a veto, not a
   readout: since the 2026_11_05 UI pass the window prints the hull's delta-v and
   says nothing about the price, because this figure is priced from the PAD and
   reads as a lie over an orbit the hull already owns (#661). */
static double ascentDvNeed(const TerrainBody &b, double apo_asl) {
    return 1.7 * std::sqrt(b.mu / (b.seaLevelRadius() + std::max(apo_asl, 0.0)));
}

/* How far above the measured terrain an ask has to sit to be armable (#614).
   The law flies a pitch schedule, not a terrain-following path, so a periapsis
   down in the hills is a mission that ends on a mountain. `surface.max_height`
   is the highest TERRAIN relief above mean sea: it says nothing about pads and
   buildings, and it says nothing about where a pad's DECK lands, because that
   height is generated terrain sampled at the pad's own dir, not a surveyed
   number -- moho_pad's deck is at ~126 m on a body authored with 800 m of
   surface amplitude, and the pole pad in e2e/fixtures/systems/870-kerbin-polar-pad.json
   stands on Kerbin's sea floor, 328 m BELOW its sea level (no shipped pad does that --
   #1007 moved the one that did, and #1063 deleted it).
   test_buildings prints every shipped pad's deck as [padalt] and pins the
   fictional system's five, so a comment quoting one of these can be checked. The
   margin is what stands in for everything the measurement leaves out -- including
   max_height itself, which is measured at load rather than authored. */
static constexpr double kGuidanceTerrainMargin = 500.0;

/* What the Guidance window can arm, in the order its "type" combo lists them
   (#612). Only Ascent has a law; the others are here so the vocabulary and the
   layout are settled before their laws do, and so Go can say WHY it is grey
   instead of simply not being there. Keep the enum and the combo's item list in
   the same order -- imgui hands back an index into that string. */
enum GuidanceType { kGuideAscent, kGuideDescent, kGuideTransfer };
static const char *kGuidanceTypeItems = "Ascent\0Descent\0Transfer\0";
/* Adding a law is a three-place edit -- this enum, the item list, and a Go
   branch -- and only the last one fails to compile by itself. This catches the
   first two: a new enumerator stops the build rather than joining the combo with
   no section and whatever prose the type test below happens to fall through to. */
static_assert(kGuideTransfer == 2, "add the new GuidanceType to kGuidanceTypeItems");

/* Rows every section reserves, counted in framed rows rather than pixels. The
   window content-fits its frame, so a section that is one sentence would shrink
   the window on selection and grow it back on the way out -- the playtest's
   complaint about the frame moving under the player (#612). Four rows: the two
   ask rows, the delta-v line, and the "one mission at a time" line a flying
   mission adds, so neither switching type nor pressing Go moves the buttons.
   A section taller than the reserve simply grows it, which is what a refusal or
   two does. Counted in rows rather than measured in pixels because the pad sits
   among rows that ui_scale and DPI both grow: a pixel reserve stops applying on
   a scaled display and the sections stop agreeing -- the same reason the surface
   map derives its height from the row metrics (uiwins.cpp). */
static constexpr float kGuidanceSectionRows = 4.0f;

/* The Guidance window (#612): which law to ask for, what to ask it for, Go or
   Cancel, and what a flying mission is doing about the ask. Drawn just after the
   Autopilot window that owns its checkbox, because its layout anchors on that
   one.
   The type is a choice about what to arm NEXT, not a property of a mission: one
   mission at a time (game.h), and the flying law knows its own kind -- so the
   combo never snaps to the mission, and Cancel does not depend on the combo.
   The fields edit Game::ascent_ask, which is NOT what a flying law is using (the
   law holds its own copy), so typing here never disturbs the mission in the air;
   it is the next mission's settings, and the readout is this ship's current one. */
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
            /* Counted always, printed only when there is an ask to judge. While a
               mission holds the hull these fields are the NEXT mission's settings,
               and a red line about them reads as a verdict on the flight: mid-burn
               it said "not enough delta-v" about a plan that was affordable at Go,
               because the comparison is the whole climb from the pad against the
               tank that is left (playtest note). */
            if(!flying) { ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.4f, 1.0f), "%s", why.c_str()); }
        };
        /* One mission at a time: ascent, descent and transfer all steer the aim
           and the throttle, so a second Go would fight the first for both
           (guidance.h). The arbiter waits for the second law; the rule is
           enforceable now, so it is enforced here -- and it gates Go only, never
           Cancel: the first probe of this window greyed the whole button row out
           while a mission flew, which left no way to stop one. It is drawn INSIDE
           the padded section, whatever type is showing, so arming a mission does
           not move the buttons either (#612 review). */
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
            /* The fields are in km because that is the scale a player thinks at;
               AscentAsk stays in metres, which is the unit the law and --ascent
               both speak, so the widget reads a local and writes it back when it
               reports a change. The apsides share a row and the plane shares
               another -- one row per pair, because four widgets on one line made
               the window ~570 px wide (playtest note).
               The format string is load-bearing, not cosmetic: InputScalar with no
               step buttons applies its BUFFER on any deactivation, edited or not
               (imgui_widgets.cpp:3855, and it scans with "%lf" whatever the
               display format says), so whatever the box shows becomes the ask the
               moment focus leaves it. "%.0f" would therefore replace the ask
               --ascent 100500 produced with 100 km, silently, on a click into the
               box and out of it. One decimal keeps every ask the flag can produce
               expressible in the box that shows it. */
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
            /* Whether a plane was asked is its own checkbox, not a magic number in
               the field: an inclination is 0..180 deg, so no value is free to mean
               "none" (#610 review). Off keeps the launch heading the pad gives us,
               which is what --ascent ALT alone asks for. The field stays drawn
               greyed when off so the frame does not change size. */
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
            /* #948: the staged plan, not getDeltaV(). Two windows used to print two
               different "delta-v" figures for the same hull (12195 here, 9490 in
               Vessel Info) and this one also refused asks on its own number, so a
               player could be told the ask was unaffordable by a figure they were not
               shown. The staged total is the same model the VAB's table runs. */
            const double dv = ship->stagedDeltaV();
            const double need = in_sky ? ascentDvNeed(*b, ask.apo_asl) : 0.0;
            if(in_sky) {
                // The row is the readout; the estimate is not on it (2026_11_05 UI
                // pass). The estimate prices a climb from the PAD -- a body-radius
                // budget that says a 100 x 100 ask costs ~3800 m/s whether the hull is
                // standing on the pad or already coasting at 125 x 125, where the real
                // bill is a circularisation burn. Printed mid-flight it read as a bill
                // and was wrong; #661 asks what the row should say when the hull is
                // already above what it is asking for. The estimate still does its
                // other job, which is refusing: see the ask guards below.
                snprintf(v, sizeof v, "%.0f", dv);
                ImGui::Text("delta-v: %s m/s", v);
            }
            /* The ask guards run whatever the state, printing under the rule in
               refuse(). That is not redundancy: they are what stands between a
               typed value and AscentLaw's ordering assert, which is an abort in
               every build -- the Makefile defines no NDEBUG. An InputDouble with
               no step buttons filters no characters at all (imgui's InputScalar
               hands the caller's flags straight to InputText and adds only
               AutoSelectAll, imgui_widgets.cpp:3819) and the buffer is scanned
               with %lf, which parses "nan" and "inf", so a typed word is a
               reachable state and a greyed Go must not be the only thing holding
               it back. */
            if(!in_sky) {
                refuse(true, "this ship is not inside a body's sky to fly from");
            } else {
                /* Every comparison here is written so a NaN fails CLOSED, and the
                   inclination field is range-tested as well as clamped. */
                refuse(!(ask.peri_asl > 0.0), "periapsis must be above the datum");
                refuse(!(ask.apo_asl >= ask.peri_asl),
                       "apoapsis must be at or above periapsis: the climb needs a ceiling");
                /* The one ceiling the delta-v line above can never supply: that
                   estimate gets CHEAPER as the ask grows, so an absurd ask would
                   read as affordable and then fail at the tanks. Past the SoI there
                   is no mission to fly anyway -- the law steers inside one body's
                   frame (flyAscent solves its conic in it). */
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

        /* One pair of buttons for every type: they act on the mission, not on the
           selection, which is why switching type cannot strand a flying mission
           without a way to stop it. */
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
        /* After a verdict flyAscent stops calling step(), so the conic, pitch and
           node are the verdict tick's numbers and stop moving. That is honest
           here because the status row above says so; it read as a live
           measurement when the row instead said "phase". */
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

/* Which way a wind row points, in eight compass names. The air's velocity is
   GROUND-relative (WindLevel, #688), so "east" means the way the air crosses the
   ground -- not the way a hull feels it, which is the airspeed printed beside it.
   Naming the octant rather than printing a signed pair is deliberate: "east -32" asks
   the reader to do a sign flip in their head, and the whole point of #717 is that a
   pilot should not have to. */
static const char *windToward(double east, double north) {
    /* Calm, in the same decimal place every caller prints to: a wind of 0.04 m/s prints
       "0.0 m/s east", which is a zero wearing a direction the file never gave (#727). */
    if(std::hypot(east, north) < 0.05) { return "calm"; }
    static const char *const kNames[] = {"east", "north-east", "north", "north-west",
                                         "west", "south-west", "south", "south-east"};
    int oct = (int)std::llround(glm::degrees(std::atan2(north, east)) / 45.0);
    return kNames[((oct % 8) + 8) % 8];
}

/* What KIND of ground a site row names (#1282). Every list of sites -- the VAB spawn
   picker, the TARGET combo, the surface map's marks -- used to print bare names, and a
   name is not load-bearing: "Northern pad" and "Northern airstrip" look alike in a
   dropdown, while the RUNWAY flag behind them decides whether a spawned hull stands on a
   900 m deck it can roll off (vehicle.cpp) or a point it cannot. So the lists say what the
   data says. nullptr for a driven site (an orbital dock, a drifting platform): calling
   that a pad is the misleading half, and it already reads as itself.
   Display text ONLY -- the row's identity stays the plain display_name, which
   selectTarget, --transfer-target and the save's pose references all match on. */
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

    /* Top bar: one fixed window, re-placed every frame so it tracks the viewport.
       Row 1 (big font) is orbital above 30 km ASL or in the inertial frame, else
       surface; row 2 the clock. */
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
            // fmt_dist, not a fixed unit: at Oort distances a meter count is 16 digits wide
            // and the old (int) cast was UB.
            char spd_s[32], alt_s[32];
            ImGui::Text("%s/s   %s", fmt_dist(spd, spd_s, sizeof spd_s),
                        fmt_dist(alt, alt_s, sizeof alt_s));
            ImGui::PopFont();
        }
        if(sys.home) {
            char line[64];
            if(fmt_cal_time(sys.home->cal, time, line, sizeof line)) {
                ImGui::SetCursorPosX((ImGui::GetWindowWidth()
                    - ImGui::CalcTextSize(line).x) * 0.5f);
                ImGui::TextUnformatted(line);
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
        /* The DPI draft belongs to this window's visit, not to the frame it was
           first drawn on: seeded here, a game that loaded ui_scale 2.0 from
           settings.json opens with the slider already at 2.00x and "Apply DPI"
           greyed, instead of offering to write 1.0 back over a saved setting
           (#116). */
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
        // #1069: this slider is the PERSISTED figure. In flight the wheel also
        // nudges the frustum -- plain wheel in free/first cam (the wheel had no
        // job there), Alt+wheel in orbit cam (plain wheel stays the distance
        // zoom) -- without moving this number; leaving Flight puts this figure
        // back (scene.cpp flightExit).
        ImGui::TextDisabled("In flight: scroll (free/first cam) or Alt+scroll nudges FOV\nfor that flight only; leaving Flight restores this. (Alt\nalso drops RCS authority to a third while it is\nheld, #1164 -- the keys keep working, gentler.)");
        // Terrain LOD: a patch subdivides while it projects wider than args.terrain_px
        // [real screen px]. 64/32 are gone: the budget is per patch, so they explode the
        // patch count and the async builder never reaches max_depth -- where the collision
        // meshes live (terrain.cpp).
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
        /* Who gets an axis when a held key and a latched autopilot law both ask for
           it (#421). The ship applies this where the two demands are still separate
           vectors; the choice applies to every ship, like the flips under it. The item
           order IS the enum order -- sas_policy.h asserts the values.
           First row of the section, and no SetNextItemWidth (2026_11_05 UI pass): it is
           the one choice here that changes how the hull answers the stick, and pinning it
           to 240 px made it narrower than every slider and combo in the window, which all
           take imgui's default fraction of the content width. (The buttons below still
           size themselves in px; they are buttons, not the column.) The key names left the labels as well -- the Controls
           window prints every binding, so a parenthetical here is a second place to
           keep true. */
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
    // capture) and same-body intercepts against a vessel or, since #873, an
    // orbital station. The solution is computed in the 3D pass, so this window
    // is readout + inputs -- and only when the user asked for a plan at all.
    drawWin(g, W_Target, [&] {
        if(xferTargets.empty()) {
            ImGui::Text("No transfer targets: no child bodies, stations or ships here.");
            return;
        }
        const TransferPlanner::XferTarget *sel = xferTarget();
        const char *cur = (sel != nullptr) ? sel->name : "none";
        /* HeightLarge, not the default: imgui's regular combo popup is eight rows
           tall (middleware/imgui/imgui_widgets.cpp:2036-2040), and a body's target
           list is bodies + vessels + EVERY building on it. Kerbin reached 15 rows
           when #1275 shipped five airstrips and three pads, and Earth has ~40 since
           the airfield tables landed, so the default silently hid the bottom of the
           list -- including the stations, which are sorted last (e2e ui/873-d was
           clicking a row that was no longer drawn). */
        if(uiBeginCombo("Target", cur, ImGuiComboFlags_HeightLarge)) {
            // "none" is a real entry so the target can be cleared from here.
            if(ImGui::Selectable("none", sel == nullptr)) {
                planner.selectTarget(std::string(), TargetKind::body);
            }
            for(int i = 0; i < (int)xferTargets.size(); i++) {
                // PushID: two rows can carry one label -- a body, a vessel and a
                // station may share a name, and the planner keeps them apart by
                // kind. (Within one kind the labels are unique for anything this
                // build spawns: dedupVehicleName on spawn, and #883 dedups
                // building labels at placement.) imgui needs an id, or the second
                // row steals the first's (the VAB site combo below does the same
                // thing for the same reason).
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
                    // By identity, and the row's KIND with it: a body, a vessel
                    // and a station can share a name, and the list shows a row
                    // for each.
                    planner.selectTarget(xferTargets[i].name,
                                         xferTargets[i].kind());
                }
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        /* Four checkboxes, one row, in the order they act (#1253 flipped the first two
           and added the last two). Compute transfer is the mode -- does this window
           solve anything at all -- and Porkchop opens the window that shows what the
           solve found: asking whether to plan before asking where to look at the plan is
           the order the window is used in. Docking and HSI open the two instruments that
           read the row picked above, so their switches live here too: the strip the HSI
           answers about is chosen by this window's combo, and the docking panel answers
           about the port pair this hull is closing on. Both left the Windows panel for
           the reason Porkchop and Guidance already left it -- one home for a switch, and
           the hub stops being where you look for something that belongs to a target.
           Every handle re-reads the flag each frame (the title bar's X, this box,
           winOpen/setWinOpen are the same pair the panel rows use), so a checkbox can
           never disagree with a window's state; what is worth avoiding is two places to
           look for it.
           One row, not a second one, and measured rather than assumed: the four rects
           land at 758..898, 906..988, 996..1071, 1079..1125, so 367 px of control
           inside the 404 px of content width the declared 420 leaves at 1920x1080 and
           the default 14 px font. All four sit on one line at y=428..448, which spends
           none of the window's declared height -- a second row would have cost 22 px of
           a fit uiwins.cpp already records as tight. If a larger ui_scale takes the row
           over, imgui wraps it onto the next line rather than clipping it. */
        /* A target is worth selecting even with no plan: its orbit is on the
           map, and its plane is one of the map's planes. Off, nothing solves,
           so the HUD burn marker, the map arc and everything below go quiet
           together. Turning it off drops an armed porkchop plan -- the countdown
           and the burn direction both need a live solution -- and "Send best"
           turns planning back on. It rides above the "no target yet" return
           because it is a mode: the setting you want is the one you leave in
           place before you pick what to plan a burn to. */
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
        /* A GROUND row (#1243) is picked to be flown AT, not planned to, and it is
           the one row whose answer does not depend on the Compute transfer box:
           ticking that on would promise a plan that cannot exist. Nothing is said
           about it here (#1253): the sentence used to read "no plan: KSC runway does
           not orbit -- fly it with the Dock/HLS readout", which sat under the plan
           checkboxes while describing a different window's instrument, and a player
           who has just picked a strip does not need it spelled out again. What a
           ground row is for is drawn in the HSI window, which the Windows panel
           lists beside Docking. */
        if(!t->plannable()) { return; }
        if(!xfer_compute) {
            /* Off is the default now (#1243), so "where did the burn arrow go" is
               the first question every player of this window hits, and a bare
               return leaves the window mute about it. Registered through
               uiTextDisabled so a case can assert the REASON rather than infer it
               from an absent row (#601). */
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
            // Seed manual mode from what auto just recommended. The stored
            // default is log10(3600) -- one hour -- which solves for no planet,
            // so switching to manual used to blank the window.
            xfer_tof_log = (float)std::log10(xfer.sol.tof);
        }
        if(!xfer_auto) {
            // The human ToF rides on the slider row: the solution block below
            // already prints a ToF line, and echoing it here as a second row
            // read as the window showing two different answers.
            /* The band is the target's own ToF range and must NOT follow the
               current value: imgui maps the pointer to an absolute fraction of the
               band on every held frame, so a band whose end IS the value decays it
               toward the floor while the button is held, and can never raise it.
               The ceiling is the porkchop range sliders' own end (one definition,
               transferplanner.h), so no grid cell can arm a plan the slider cannot
               show; the floor is the 60 s every sweep starts at. A value outside
               the band can only come from switching to a shorter-period target, and
               the grab sitting at the end says so before a touch corrects it. */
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
        /* The solve belongs to the target it was computed FOR, and xfer.valid
           outlives a combo change by a frame, so pair on the IDENTITY rather
           than on valid alone -- the map draws its leg under this same test.
           Skipping it shows the new target's label over the old target's
           numbers for one frame, which puts the capture node a whole body
           radius off (#405).
           The SUBJECT is half of the identity too (#809): a plan is a pair of
           states, so a block that names the hull you are looking at must not
           print the dv of the hull you left. Nothing should get here mismatched
           -- select_vehicle drops the solve -- but printing nothing beats
           printing a number nobody could burn. */
        if(!xfer.valid || xfer.target != planner.xfer_sel || xfer.subject != g.ship) {
            ImGui::Text("No transfer solution for this target / ToF.");
            return;
        }
        const TransferSolution &sol = xfer.sol;
        char dist_s[32], time_s[40];
        ImGui::Text("dv depart:  %08.1f m/s", sol.dv_departure);
        if(can_capture) {
            /* sol.r_cap is a capture periapsis RADIUS around the target, so the
               plan reads as a height above the TARGET's own sea level (#405).
               A body solve always has one: planTransfer only sets a capture leg
               when r_cap > 0, and a body's r_cap is its sea-level radius plus
               the near-body shell edge. A station has no sea level and no
               capture shell, which is why it is not in this branch. */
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

        // Axis ranges. Off = auto (departure 0..one target period; ToF 60 s..
        // three). On = the sliders, whose ends scale with the target: a fixed
        // ceiling cannot express a Mars window, let alone a 1-revolution
        // phasing leg, and it silently clamped the seeded range to a week.
        // No readout here: the x:/y: lines under the plot already give the
        // range actually swept, and this window has no rows to spare at 720p.
        const double period = planner.pc_period > 0.0 ? planner.pc_period : 86400.0;
        // 3x/9x the auto end, but never below the week the sliders used to
        // stop at: a moon's three periods are hours, and a player exploring
        // past them should not find the handle shorter than before.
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

        // Heatmap: total dv over (departure delay x, time of flight y), stored ToF-major
        // (rows = ToF, cols = departure). Drawn as a texture, not ImPlot::PlotHeatmap:
        // that indexes its color LUT with the raw cell value, so the no-solution (NaN)
        // cells read out of bounds and assert.
        // Color scale [dv_min, dv_hi]: dv_hi is the 95th percentile, not the absolute max
        // -- the dv surface has a narrow unphysical spike at the shortest ToFs.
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
        /* Overlays on the heatmap. Data -> pixel: x is departure delay from the
           instant the grid was POSTED (pc_computed_at), y is ToF, and the uv
           pair above flips the texture, so tof_lo is at the BOTTOM of the quad.
           Both spans are guarded because the range sliders can be dragged flat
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
            /* The range sliders set the next sweep's window, and a sweep is
               n x n Lambert solves on the worker: draw the crop box before it is
               paid for. Only lines inside the swept range -- outside it there is
               nothing on this image to crop. They run 2 px past the plot at both
               ends: a line that stops exactly at the border is hard to tell from
               the border once the heatmap's colours reach it, and the stubs say
               "this belongs to the axes, not the picture" without reaching into
               the widgets above and below. */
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
            /* The armed plan: the Target window counts down to this departure
               and the axis is delay from the sweep, so subtract the stamp the
               grid was posted at. Its ToF is the pin "Send best" set -- or
               whatever auto recommends, if Auto came back on -- and a plan is
               only ever armed with planning on, so the fallback is a solve that
               found nothing. Off the swept range, nothing draws: the plot shows
               what was swept, and the Target window still carries the plan. */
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
        // Body to map: item 0 = "active ship's body" (surfmap.body == nullptr, so the
        // map follows the ship).
        // This list is rebuilt every frame the window is open, so the vector is
        // static (reserved once) and the item-0 label is a static buffer: the only
        // long string here was that label. It used to say "the other 18 push_backs";
        // since the asteroid catalogue it is one per body -- 85 in solar_system.json,
        // 659 in _full (the reserve below tracks sys.bodies, not a literal). Whether a
        // 659-row combo is a usable widget is a different question, and it is #797's.
        // sm_active is static too so sm_items never
        // outlives the bytes it points at, even though Combo consumes it in place.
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
        /* Which picture, and at what level (#745). Both read the table in surfmap.h, so a
           new map type (a wind field, an air-temperature layer) is one row there and no new
           widget here. A type with ONE level shows that level as text rather than as a menu
           with a single item: a dropdown nobody can take up is a widget lying about a
           choice. Changing the type re-bakes -- the base is one buffer -- so it is disabled
           mid-sweep like Refresh. The level follows the type: a type's first level is its
           default, so a new type can never be left holding a level it does not offer. */
        static const char *sm_types[kMapTypeCount];
        for(int i = 0; i < kMapTypeCount; i++) { sm_types[i] = kSurfMapTypes[i].name; }
        if(sm_busy) { ImGui::BeginDisabled(); }
        /* Narrow on purpose, and always a dropdown: the window's default item width is the
           whole content region (which is what the Body combo above wants), at which width the
           map type cannot share a line with Refresh/Reset, and the row the map type lives on is
           crowded. So both choosers are sized to their content. The level stays a COMBO even
           while it has one option -- a label there would be a second kind of widget in a space
           built for one, and the option list is the same table either way. */
        ImGui::PushItemWidth(126.0f);
        int sm_type = g.surfmap.map_type;
        if(uiCombo("Map", &sm_type, sm_types, kMapTypeCount)) {
            g.surfmap.map_type = sm_type;
            g.surfmap.level = (int)kSurfMapTypes[sm_type].levels[0];
        }
        ImGui::SameLine();
        /* The level chooser is table-driven and ONE code path: its items are the levels THIS
           type offers, so picking a level the picture cannot draw is not reachable, and the
           combo's index is a position in that list rather than the global level enum -- a state
           left holding a level the type does not list (a type change, a level added to the
           table later) is looked up and healed instead of indexing out of range. Narrow like
           the map type: this line is crowded, and a label instead of a dropdown would put a
           second kind of widget in a space built for one. */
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
        // Overlay-only: the terminator is pre-baked as a separate texture, so
        // toggling it is a free show/hide (no re-bake, no need to disable mid-sweep).
        // It reads over any base, including a temperature map -- where it darkens the very
        // night the field already prices cold. That is two views of one terminator, and it
        // is what the player asked for: the cold side AND why (#745).
        bool shade = g.surfmap.shade;
        if(ImGui::Checkbox("Sun shading", &shade)) { g.surfmap.shade = shade; }
        ImGui::SameLine();
        // Overlay-only: no re-bake, so no need to disable it mid-sweep.
        bool sml = g.surfmap.site_labels;
        if(ImGui::Checkbox("Site labels", &sml)) { g.surfmap.site_labels = sml; }
        /* The map is a SNAPSHOT (#746): it is taken at the instant of the last Refresh, body
           pick or map-type change, and nothing redraws it while the sim runs. That was
           harmless while the only picture was an albedo, which does not change. It draws a
           temperature field now, and a frozen hot spot reads like weather that has stopped --
           the subsolar point does not walk across Duna while the clock in the corner does, and
           the terminator overlay is frozen from the same instant. Say which instant, in the
           space "mapping ..." already owns, and say it WHILE a fresh bake is in flight too:
           those on-screen pixels are the oldest they ever get, so the moment their age matters
           most is exactly the moment the replacement has not landed. Same number
           --surfmap-log prints as t=. */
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

        // map_px is the overlay law (equirect.h:equirectOverlayPixel), not equirectPixel's
        // (h-1) texture rows -- deliberate: continuous screen coords keep the ship dot, the
        // graticule, the site markers and the hover inverse consistent with each other. They
        // disagree with the colour sample by at most half a map row, and that bound is now
        // equirectOverlayGap(h) with a test behind it instead of this comment (#845).
        // Zoom/pan fold in here so every overlay tracks the view.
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
        // Reused: one entry per VAB pad on the mapped body, rebuilt every frame
        // the window is open. The name pointers are into the body's pads, which
        // outlive the frame. One entry per thing the window DRAWS (#1133's rule), so a
        // site that straddles the seam occupies two entries -- see the wrap below.
        static std::vector<SiteMark> site_marks;
        site_marks.clear();
        site_marks.reserve(sm_body->pads.size() * 2);
        for(const StaticBuilding *p : sm_body->pads) {
            if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
            // Driven sites have no FIXED surface lat/lon: an orbital pin would
            // land on the default dir (the pole), and an air platform's anchor
            // goes stale within the hour as it drifts. Both are on the orbital
            // and Tracking maps now (drawMapStations, #872); a live pin here is
            // still a follow-up.
            if(p->driven()) { continue; }
            double lon, lat;
            equirectLonLat(p->dir, lon, lat);
            const ImVec2 px = map_px(lon, lat);
            site_marks.push_back({ px, &p->display_name, &p->id, lon, lat,
                                   p->isRunway(), false });
            /* The map's left and right edges are the SAME meridian, so a glyph that
               touches one is half clipped and the other half belongs at the far edge.
               That used to be a bare triangle painted inline in the loop below, which
               the name board, the hover scan and [surfmark] never saw (#1324): pan to
               the other side and the player gets a mark with no name anywhere near it
               and a cursor line with no `site:` at all -- Earth's Heathrow (lon
               359.5625) is 0.6 px off the right edge at the whole-planet view. Making
               it a mark is what fixes all three at once, and it also makes two authored
               sites straddling lon 0 clash on the board like any other pair instead of
               hiding 504 px apart in image space. */
            if(px.x - sm_img_min.x < sr || sm_img_max.x - px.x < sr) {
                const bool off_left = px.x - sm_img_min.x < sr;
                const ImVec2 q(off_left ? px.x + sm_img_w_s
                                        : px.x - sm_img_w_s, px.y);
                /* ... but only when that copy is somewhere the player can see. The map
                   does not tile when zoomed (sm_scale runs to 8), so past scale 1 the
                   wrapped pixel is a thousand px away, off screen: a mark out there
                   claims name ground nobody looks at and publishes a row for ink the
                   clip throws away. At scale 1 -- the whole-planet view where this
                   actually bites -- the copy is always inside the viewport. */
                if(q.x > sm_p0.x - sr && q.x < sm_vp_max.x + sr) {
                    site_marks.push_back({ q, &p->display_name, &p->id, lon, lat,
                                           p->isRunway(), true });
                }
            }
        }
        /* The MARKS, published by the code that draws them. --surfmap-log's sites=
           counts the flag filter inside the BAKE (src/surfmap.cpp), which is a different
           file from this loop: change the filter or the loop here and sites= stays green
           while the window draws no triangle -- and "the pad is not on the surface map"
           is exactly what #1133 was filed about. So the window says what it marked, on a
           gate like the other window logs: one row per mark, each carrying the count, and
           one marks=0 row when the body has none -- so a set that vanishes mid-run cannot
           hide behind the rows an earlier frame printed.
           Degrees, not pixels: px is the player's pan and zoom, and a case that reddens
           when a window is resized pins nothing about the feature (#872 says the same
           about its size gate). */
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
            /* A STRIP gets its own mark (#1284): apex down and cool where a pad points up
               in amber. Same three offsets mirrored, so the marks stay one shape family,
               and the pair differs in two channels at once -- Kerbin now ships eleven of
               these, and telling a strip from a pad across a whole map should not need the
               label read first. */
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
            /* #1319: where each name is ALLOWED to go is decided before anything is painted,
               and decided BACKWARDS. A name claims the patch of map it writes into and a name
               that cannot find clean ground is dropped; the triangles all still paint, so what
               goes missing is a NAME, never a site. Backwards, because glyphs paint in loop
               order and so the LAST one wins the pixels: the pair this ticket is about, Northern
               airstrip and Northern pad, lands 0.08 px apart, which means the amber pad triangle
               sits on top of the cyan strip one. Claiming forward gave that triangle the strip's
               name -- one mark, two answers. Loop order is the bake's site order (authored
               order), so the answer is the same every frame and no name flickers while the map
               sits still. Right of the glyph is the convention; a name moves to the glyph's left
               when the right is taken or would run off the picture, which is what lets BOTH of
               the shipped pair print at the whole-planet view (16 px of clean map between them).
               The label rects are worked out before the rows print, because "hidden" is a
               decision the log has to admit to: label="drawn", "hidden" (no clean ground for
               this name) or "off" (the player turned Site labels off), plus side="right"/"left"
               saying which face of the glyph the name took. The kind rides along because it is
               the same term the glyph chooses with: the shape is for the player, kind= is what a
               case can read (#1284). Reused like site_marks above -- this runs every frame the
               window is open. */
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
                 copies (#1324). The copy at the site's own pixel gets first say on name
                 ground: it is the mark the player reached by panning to that site, and
                 it always shows at least as much of its glyph as the wrapped copy does
                 (Heathrow's home glyph is 0.6 px inside the right edge, so 5.6 of its
                 10 px are on screen; the copy on the left shows 4.4. Charles de Gaulle's
                 copy shows 1.3). Measured with a single claim pass, on Earth at the
                 whole-planet view: CDG's copy -- 3.7 px outside the right edge, a sliver
                 of a sliver -- took the strip beside Heathrow, and Heathrow's own row
                 came back label="hidden". */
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
                // No seam special case here: the wrapped copy arrived as its own
                // SiteMark (see the build above), so it paints, claims name ground
                // and answers the cursor exactly like the copy at home (#1324).
                tri(m.px, m.runway, fill);
                const char *nm = m.name->c_str();
                const SurfLabelRect &want = sm_want[i];
                const bool draw_label = sm_named[i] != 0;
                const char *label_s = !g.surfmap.site_labels ? "off"
                                    : (draw_label ? "drawn" : "hidden");
                // Which side of the glyph the name ended up on, "-" when it has none. The one
                // fact about the placement a case can read: the shipped pair is 0.08 px apart, so
                // side= differing is what says they are two readable names rather than one smear.
                const char *side_s = sm_named[i] == 1 ? "right" : (sm_named[i] == 2 ? "left" : "-");
                if(sm_pub_due) {
                    /* marks= counts DRAWN copies, so a site that straddles the seam is
                       counted twice and twin= says which row is which. Without the
                       column the count looks like a site appeared out of nowhere; with
                       it a case can still pin "every id once" over the untwinned rows. */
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
                /* #1283: which way the hull is going OVER THE GROUND, drawn from the dot.
                   view.surf_vel is the COM's velocity in THIS body's rotating frame
                   (render.cpp:comStateIn), so a parked hull reads ~0 and the arrow falls
                   inside surfTrackArrow's deadband -- the same reason the dot stands still on
                   its own body. The length scale is a fixed pixels-per-m/s and deliberately
                   not sm_scale: the arrow answers "how fast over the ground", and zooming in
                   must not make the hull faster. surfTrackArrow (equirect.h) does the
                   ENU -> image mapping and its clamps; a case pins those figures rather than
                   the pixels. */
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
                    /* A head, two strokes off the tip at +-25 deg. Fixed length rather than
                       a share of the shaft: at 4 m/s the shaft is the 6 px floor, and a head
                       that scales with it would be a dot. */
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
                /* #1321: a NOSE tick for a hull the arrow will not draw. The deadband is right
                   about velocity -- a parked hull's ground speed is physics jitter, and the
                   bearing of jitter is not a heading -- but the hull still has a nose, and on a
                   windy body that nose moves: a hull left on north_airstrip turns about 0.16
                   deg/s in Kerbin's 5 m/s surface wind (0.004 deg/s with the wind zeroed in the
                   system file), so a craft parked on an apron is not facing the way it was left.
                   The dot gave a player no way to notice. This is attitude, not speed, so the
                   deadband does not apply to it, and it appears only where the arrow is absent:
                   two directions from one dot would be two answers to one question. */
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
                /* Published on the same gate as the site marks (#1284's kind= did the same
                   trick): the figures the arrow is built from, so a case can hold the wiring
                   -- rotating-frame velocity, the east/north basis, the clamps -- still.
                   hdg= is dashed when the arrow is not drawn, because the bearing of physics
                   jitter is not a heading (#1283: a hull parked on the pad wandered 16 deg ->
                   122 deg before the deadband), and [surfinfo]'s dash-for-absence is the
                   spelling this log already shares. */
                if(sm_pub_due) {
                    char hdg_s[16];
                    if(ar.len > 0.0) {
                        double hdg = std::atan2(vE, vN) * 180.0 / std::numbers::pi;
                        if(hdg < 0.0) { hdg += 360.0; }
                        snprintf(hdg_s, sizeof hdg_s, "%.1f", hdg);
                    } else {
                        snprintf(hdg_s, sizeof hdg_s, "-");
                    }
                    /* nose= is the hull's own bearing over the ground -- attitude, printed
                       whether or not an arrow was drawn, and the only direction a parked hull
                       has (#1321). It is the same figure the Surface window's Hdg row and
                       [surfinfo]'s hdg= carry, so a case can hold the map's tick against the
                       number the pilot reads. */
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
            /* The hovered point inverts map_px -- both halves of the overlay law, in
               equirect.h now rather than written twice here (#845). The unit direction feeds
               GetTerrainHeight straight: the map is baked in the same rotating frame
               (equirect.h). "elev" is above SEA LEVEL, like the Surface window's ASL.
               WHICH place this line answers (the ticket's third question, decided here): the
               exact point under the mouse, not the centre of the pixel under it. The readout
               names a lat/lon, and its elevation, wind and ground kelvin are that lat/lon's,
               so the line is self-consistent and agrees with the dot the cursor is aiming at.
               The colour underneath is a different sample -- up to half a row away, which is
               equirectOverlayGap(h): 0.35 deg at the 512 default bake, 0.09 at 2048, and the
               width of a published wind band is far wider (#781 caps the bake at 4096). The
               alternative, quoting the bake's pixel centres, would agree with the swatch and
               disagree with where the line says it is looking. */
            double lon = 0.0, lat = 0.0;
            equirectOverlayLonLat(sm_u, sm_v, lon, lat);
            const glm::vec3 dir = equirectDir(lon, lat);
            char elev_s[32];
            /* This point's height above the sea-level datum -- the coordinate the wind profile
               is keyed on (#688) as well as the number the line prints. Hoisted because two
               readers want it and a second GetTerrainHeight call would be a second answer. */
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
            /* #1319: and who else stands under that same mark. Dropping a name is only a fair
               trade if the name can still be had, and this line is where it is had -- the Kerbin
               northern pair is 0.08 px apart on screen, so at any zoom a player can use one of
               the two names has nowhere clean to go. Measured MARK to MARK, not mouse to mark:
               the sentence being said is "these sites stand in one glyph", and two marks 14 px
               from the cursor on opposite sides of it are 28 px apart. The count is all of them;
               the line names the two nearest and leaves the rest to the number. */
            const SiteMark *u0 = nullptr, *u1 = nullptr;
            float u0d = kHereR2, u1d = kHereR2;
            int under_n = 0;
            if(near != nullptr) {
                for(const SiteMark &m : site_marks) {
                    /* By id, not by entry: a seam twin is the SAME site painted twice
                       (#1324), and "site: Heathrow (+1 here: Heathrow)" would be a
                       nonsense sentence about one airfield. */
                    if(m.id == near->id) { continue; }
                    const float dx = m.px.x - near->px.x;
                    const float dy = m.px.y - near->px.y;
                    const float d2 = dx * dx + dy * dy;
                    if(d2 > kHereR2) { continue; }
                    /* And skip a second copy of a site already counted here: the sentence
                       is about SITES standing in one glyph, and a wrapped map draws one
                       site twice -- counting both copies would inflate (+N) and could name
                       the same airfield twice ("Charles de Gaulle, Charles de Gaulle",
                       #1324). Sites that merely look alike are untouched: only an exact id
                       match is dropped. */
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
                // A cut line loses the SECOND name, which is the whole point of the suffix -- the
                // two sites would read as one again (#726). ~105 bytes for two shipped names today.
                assert(sn > 0 && sn < (int)sizeof site_s);
            }
            /* #745: on a temperature map, the number UNDER THE CURSOR rather than a legend
               line of its own -- the window is a fixed aspect ratio and every extra row costs
               the map itself, and the reading a player wants is "how hot is THIS spot". It goes
               through surfmapGroundT with the star the picture was BAKED under, so it is the
               colour under the cursor expressed as a number, not a fresh sample of a sun that
               has since moved (#687: measured or recomputed, never both at different instants).
               Shown in Celsius because this is weather -- a ground you could stand on reads as
               -58 C and not as 215 K -- while every log row and atlas row for the same place
               stays kelvin, which is the unit the files and the laws speak. */
            char gt_s[48] = "";
            /* The published picture belongs to ONE body and ONE map type. A body pick posts a
               re-bake but keeps drawing the old pixels, and lat/lon/elev on this line come from
               the body NOW on screen -- so quoting the authored anchor of the new body against
               the old body's colours prints a number that belongs to neither, and prints it for
               a world this very decision refused (seen live: switching Kerbin->Moho showed
               Moho's elevation and Kerbin's +10.0 C for ~150 ms). While the two disagree, the
               line dashes and says the picture is on its way (#687's two instants, #726's
               absences kept apart). */
            const bool sm_bake_here = g.surfmap.body_name == sm_body->name;
            if(g.surfmap.baked_type == kMapTemperature) {
                if(!sm_bake_here) {
                    snprintf(gt_s, sizeof gt_s, "  ground - (rebaking)");
                } else if(g.surfmap.temp_ok && g.surfmap.baked_sun_valid) {
                    /* #793: the kelvin beside a pixel now knows the ground under it, so the
                       `elev` this same line prints and the temperature next to it are one place
                       instead of two. Same caveat the wind row below carries: the sweep asked with
                       the FLOAT elevation it stored for the pixel's centre, while the cursor asks
                       with the live terrain height at the exact point under the mouse -- over a
                       ridge those differ by tens of metres, and a steep slope is where the number
                       can outrun the swatch. The profile behind both is one profile, and
                       Surface::relief_K is the one predicate deciding it exists at all.
                       #794 adds the other half of "that pixel's number": if the bake painted a
                       LAGGED ground, the cursor has to lag too, or a picture whose hot spot sits
                       three hours past noon gets read as if it peaked at noon. The lag is the only
                       difference between the two calls below. */
                    const double relief = sm_body->surface.relief_K(sm_elev);
                    const double gt = lagTauActive(g.surfmap.temp_lag_tau)
                        ? groundTemperatureAt(g.surfmap.temp_anchor_K, g.surfmap.temp_knob,
                                              groundForcingLagged(g.surfmap.temp_lag_tau,
                                                                  glm::dvec3(dir),
                                                                  g.surfmap.baked_sun_dir),
                                              relief)
                        : surfmapGroundT(g.surfmap.temp_anchor_K, g.surfmap.temp_knob,
                                         glm::dvec3(dir), g.surfmap.baked_sun_dir, relief);
                    /* ... and the ONE WORD saying which rung priced it (#858). The dossier's
                       `ground anchor  106.4 K  (DERIVED: sun + albedo)` row, --solar-log's
                       underfoot_src= and --surfmap-log's anchor_src= have carried this since
                       #801/#636; the cursor was the readout left printing the number bare, in
                       the same typography for a published figure (Earth) and our own
                       sun+albedo arithmetic (Io) -- which is the confusion #722 was filed
                       about. It names the ANCHOR, not the sample: the number beside it is this
                       pixel's temperature at this elevation under the bake's star, while the
                       word is where the anchor those pixels were painted from came from. */
                    char rung_s[24] = "";
                    if(!g.surfmap.temp_rung.empty()) {
                        snprintf(rung_s, sizeof rung_s, " (%s)", g.surfmap.temp_rung.c_str());
                    }
                    const int gn = snprintf(gt_s, sizeof gt_s, "  ground %+.1f C%s",
                                            celsiusOf(gt), rung_s);
                    // Same reason as the wind row's assert below: a truncated line here would
                    // drop the RUNG WORD and put a computed figure back into the plain
                    // typography #858 exists to break. Unreachable at 5 bytes of word today.
                    assert(gn > 0 && gn < (int)sizeof gt_s);
                } else {
                    // Which absence, in three words: a bare dash would merge "this world has no
                    // ground" and "nobody stated a swing" back into one (#726). The full
                    // sentence is in --surfmap-log's note=, and the reason lives in the atlas.
                    snprintf(gt_s, sizeof gt_s, "  ground - (%s)",
                             g.surfmap.temp_block.empty() ? "unavailable"
                                                          : g.surfmap.temp_block.c_str());
                }
            }
            /* #769: on a wind map, the same idea one axis over -- the speed and direction of the
               air OVER THE PIXEL under the cursor. It goes through the profile the picture was
               BAKED with (g.surfmap.wind_rows) at this point's elevation. Same rows, same law --
               but not the same SAMPLE as the colour beside it: the sweep asked with the float
               elevation it stored for the pixel's centre (surfmap.cpp's elevs[]), while the cursor
               asks with the live terrain height at the exact point under the mouse, which is also
               the `elev` this line prints. Over a ridge those differ by tens of metres and the
               number can outrun the swatch; that is the cursor reading the place and the swatch
               reading the cell, and the row set behind both is one set. The Surface window's Wind:
               row two windows away reads the same table at the hull's altitude. Dashed with the
               reason, because "no air" and "air the file states no wind for" are different news
               (#726). */
            char wind_s[48] = "";
            if(g.surfmap.baked_type == kMapWind) {
                int wn;
                if(!sm_bake_here) {
                    wn = snprintf(wind_s, sizeof wind_s, "  wind - (rebaking)");
                } else if(g.surfmap.wind_ok) {
                    /* The cursor's own lat/lon, because a row can answer for one band of the
                       body and not for this pixel (#767). Same degrees as the lat/lon the line
                       prints beside it, so the place asked about and the place echoed are one
                       place. The speed is the horizontal one: the picture is a ground field. */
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
            /* Wrap at the window. The payload of a crowded readout is its TAIL: at the shipped
               504 px map this row measured 920 px of text, so the "(+3 here: Charles de Gaulle,
               Frankfurt)" names -- the only way to find a mark whose own name the declutter board
               dropped, #1319 -- were drawn past the clip and never reached the player. The row
               costs a second line only in the crowded case. */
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

    drawWin(g, W_Debug, [&] {
        /* --- dev-only options ---------------------------------------------
           These change what OTHER windows offer, which is why the window is in
           every scene set: they have to be reachable before a game is running.
           The first is the Load sheet's save locations -- tick it and the e2e
           fixture saves appear as one game ("fixtures"), so a case's starting
           state can be reproduced by hand instead of with --load. */
        bool fixtures = std::find(g.extra_save_roots.begin(),
                                  g.extra_save_roots.end(),
                                  kFixtureRoot)
                     != g.extra_save_roots.end();
        /* kFixtureRoot is cwd-relative on purpose (save.h), so outside a repo
           checkout -- a packaged build, or the game run from elsewhere -- there
           is nothing to add and ticking the box would do nothing at all. Say so
           rather than offer a control that lies. */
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

        /* One switch, two effects: the defs marked "testship": true appear in the
           VAB's Load picker, and the dev tree joins it. They are the same kind
           of content -- scenario ships that are not player-facing -- and a
           player who wants one wants the other. */
        ImGui::Checkbox("Dev vehicles in the VAB picker", &g.dev_vehicles);
        if(!std::filesystem::exists(kFixtureVehicleRoot)) {
            ImGui::TextDisabled("(no %s/ here)", kFixtureVehicleRoot.c_str());
        }
        ImGui::Separator();

        /* #741: the clock block goes through uiText rather than ImGui::Text, which is what
           puts these rows in --ui-list's dump (#601). Until now the one UI readout that
           reads the SUN was the one readout no test could see: solarSecOfDay() and
           subsolarLonLat() have 73 pins in tests/test_solar.cpp, and the wire from them to
           this row had none. */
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
        /* Everything below is the flown vessel's state. With no vessel (title,
           Space Center) the options above ARE the window -- which is what lets
           the window sit in every scene set. ui::Window ends the window itself,
           so returning from the body is safe. */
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

        /* The power balance is no longer here (#649, closing #646): the EC VERDICT -- is
           this ship paying for its systems, and what is refusing -- is a readout a player
           needs, not a dev overlay's reward for knowing F1 exists. It lives in the Systems
           window, listed in the Windows panel. What stays on this overlay is the anatomy
           behind that verdict: which channel is worth what, and what the hull asked of it.
           That is a deliberate line, not #646's rule with an exception -- a pilot flies on
           the verdict and the Angular rate row; the per-channel figures answer "why", and
           #646 never asked for those to be on the flight screen. */

        /* THE STEERING DETAIL, off Vessel Info and in here (2026_11_05 UI pass): the
           player's window was carrying six rows about actuators when what a pilot reads
           flying is whether the hull is turning -- which is the Angular rate row, still in
           Vessel Info. What each channel is WORTH, what it SPENT and what was ASKED of it
           stay answerable -- just not on the flight screen. Vehicle::AttitudeDelivery in
           vehicle.h is still the one place that says what each channel measures and why
           the gap is not always positive, and these rows are still uiText, so a test can
           read them off the screen (#601). --steering-log prints the same set as numbers
           for a run that has no window open at all. */
        ImGui::Separator();
        ImGui::Text("Steering");
        {
            const Vehicle::AttitudeAuthority auth = ship->attitudeAuthority();
            const glm::dmat3 ax = ship->attitudeBasis();
            const Vehicle::AttitudeDelivery del = ship->attitudeDelivery();
            /* The wheels' authority as the flight model bills it RIGHT NOW: the wheel
               rows of AttitudeAuthority, gated by power exactly as the laws gate them
               (#418: a dead ship reads dead), and quoted PER SHIP AXIS because a drum
               levers torque along its own axis and nothing else (#576). Every shipped
               wheel part is a triad housing (#593); a single drum stacked along the
               stack reads e.g. 100 / 0 / 0. The part window quotes each part's own
               rating (#572). The spend beside it (#599) is what turned the hull last
               substep, so the gap on one axis is what the hardware refused there. */
            const std::array<double, 3> wh = torqueRpY(del.wheels, ax);
            const std::array<double, 3> wr = actuatorRpY(auth.wheels, ax);
            uiText("Wheel torque (R/P/Y): %.0f / %.0f / %.0f N m, spent %.0f / %.0f / %.0f",
                   wr[0], wr[1], wr[2], wh[0], wh[1], wh[2]);
            /* #608: on a hull whose only steering is the gimbals, the steering IS in the
               throttle -- tvcTorque rides the thrust the last ApplyThrust armed, so it
               reads 0 while the ship coasts. Quoted current/possible like the thrust row;
               it is a disk, not a ball (#425), so pitch and yaw only -- a nozzle levers
               nothing about the stack. Only when the hull has gimballed engines to rate. */
            if(auth.tvcTorqueAvailable > 0.0) {
                const std::array<double, 3> tv = torqueRpY(del.tvc, ax);
                uiText("Gimbal torque, pitch/yaw (this tick / full throttle): %.0f / %.0f N m, spent %.0f / %.0f",
                       auth.tvcTorque, auth.tvcTorqueAvailable, tv[1], tv[2]);
            }
            /* What the hull's fins are WORTH (#426), per ship axis -- the third actuator
               channel, and the one that answers "my wheels are dead, does this hull still
               steer" on an airframe. It moved out of Vessel Info in the same pass as the
               other two (2026_11_05): three per-axis rating-and-spend rows is anatomy,
               whatever the part list decides to show. The spend beside the rating is the
               air's answer, so it reads 0 in vacuum and droops past stall_angle (#494) or
               under a swept plate (#483). */
            if(!auth.surfaces.empty()) {
                const std::array<double, 3> sh = torqueRpY(del.surfaces, ax);
                const std::array<double, 3> sr = actuatorRpY(auth.surfaces, ax);
                uiText("Surface torque (R/P/Y): %.0f / %.0f / %.0f N m, spent %.0f / %.0f / %.0f",
                       sr[0], sr[1], sr[2], sh[0], sh[1], sh[2]);
            }
            /* The ring (#595) -- the fourth channel, and the one that answers "this
               hull has no wheels and no burn; can it still point". The rating is what
               the bells have LEFT: a held translation key owns them first (rcsPlan runs
               before the capability walk), so this row shrinks while the player is
               strafing, which is the priority being visible rather than a bug. The
               spend is the ATTITUDE share of the firing only -- the force a key asked
               for belongs to the [rcs] row, not to this record. */
            if(!auth.rcs.empty()) {
                const std::array<double, 3> rh = torqueRpY(del.rcs, ax);
                const std::array<double, 3> rr = actuatorRpY(auth.rcs, ax);
                uiText("RCS torque (R/P/Y): %.0f / %.0f / %.0f N m, spent %.0f / %.0f / %.0f",
                       rr[0], rr[1], rr[2], rh[0], rh[1], rh[2]);
            }
            /* THE ASK (#599). Shown even at zero, because zero is the answer flight/96's
               post-cutoff drift and #640 had to infer from behaviour: SAS lit, throttle
               shut, a law handed no authority asks nothing, so nothing is spent and the
               hull drifts. */
            const std::array<double, 3> ak = torqueRpY(del.asked, ax);
            uiText("Steering asked (R/P/Y): %.0f / %.0f / %.0f N m",
                   ak[0], ak[1], ak[2]);
            /* The air-relative pair (#498), moved here from Surface Info in the same
               pass. The CONIC pair it used to sit beside is gone from the Orbital
               window (2026_11_06): that direction stays a HUD billboard (render.cpp:809-
               816) and [orbinfo]'s prg=. Inside an atmosphere on a rotating body the
               conic prograde is mostly the ground's own motion (~175 m/s at Kerbin sea
               level), so the two differ by ~16 deg for the same plane flying dead on the
               air and both are right -- which is exactly why this row is a
               reference-frame diagnostic and not a flight readout. Dashed when there is
               no air or no flow with a direction: the same kAoAFlowFloor rule as AoA
               (Beta's test is stricter still -- a flow can have a heading and no yaw,
               #787), because a parked hull's ~1e-4 m/s of jitter has no heading. */
            if(view.air_dir_valid) {
                uiText("Prg (air): %.2f", glm::degrees(glm::angle(facing_dir, view.air_dir)));
                uiText("Rtg (air): %.2f", glm::degrees(glm::angle(facing_dir, -view.air_dir)));
            } else {
                uiText("Prg (air): -");
            }
        }

        ImGui::Separator();
        ImGui::Text("Aero");
        /* The airframe's physics readout, under its own heading. It sits with the steering rows
           above because they answer the same question -- what each force is worth and where it
           acted -- and because --drag-log / --steering-log print these same figures with no
           window open. Every row is uiText so a case can read it off the screen (#601) and pin
           it against [drag] (flight/1388-a/c). Twice moved, SURFACE -> Telemetry -> here; the
           fields never moved: same struct, same [surfinfo] log. */
        if(ship) {
            /* #450: Beta, the yaw-plane half of the same pair. AeroFrame has computed
               it every substep since it was written, and until now nothing in the game
               read it -- the sideslip that decides how a ship behaves sideways reached
               the forces only implicitly, through the hull silhouette and each part's
               partCd, with no instrument for it. It is also the number #463's silhouette
               cache is keyed on next to AoA, so a readout that shows only AoA cannot
               explain its own drag area. The [drag] line has printed it since #463; this
               is the pilot-facing one. Dashed on beta's own floor (lastDragBetaValid:
               the AoA flow floor plus "the flow is not along the hull's up axis",
               constants.h:kBetaIllCondDeg) -- a parked hull in wind has plenty of flow
               and still no sideslip to show (#787). #482 (a held rudder throwing an
               airframe into a 100 deg sideslip) is what this row exists to make
               visible. */
            if(ship->lastDragBetaValid) {
                uiText("Beta: %.2f", glm::degrees(ship->lastDragBeta));
            } else {
                uiText("Beta: -");
            }
            /* #485: that AoA is ONE attitude number for the whole ship. What the law
               actually acts on is a set of angles -- each surface's own, from its own
               mount since #453 and from the flow at its own offset since #483 -- so
               show the SPREAD across them and how many were read. On a rotating
               airframe the spread is the point: a twin pair straddles the rotation
               axis, so its halves differ in SIGN mid-swing. A neutral control surface
               is counted only while something wants it -- the F4 overlay, --drag-log, or
               an open part window on that steering part (#492) -- because recording it
               costs the flow+frame its neutral early-out exists to skip; every lifting
               surface is always counted. So this line's SPREAD can change when you open
               a part window; that is not a bug in the spread, it is one more surface
               having been measured. --drag-log prints the same numbers per
               surface as [surface], and each surface's own arrow in the overlay carries
               its own angle. */
            float amin = 0.0f, amax = 0.0f;
            int nsurf = 0;
            for(const Part *p : ship->parts) {
                /* #732: this row is a spread of ANGLES, so it asks the angle gate, not
                   the row gate. A surface broadside to the flow is billed and appears on
                   [surface] with a=-; averaging a refused angle into this line would be
                   the same invention drag.h refuses. */
                if(!p->aeroAngleValid || p->def == nullptr) { continue; }
                if(nsurf == 0) { amin = amax = p->aeroAlphaDeg; }
                else {
                    amin = std::min(amin, p->aeroAlphaDeg);
                    amax = std::max(amax, p->aeroAlphaDeg);
                }
                ++nsurf;
            }
            if(nsurf > 0) {
                uiText("Srf: %+.1f..%+.1f x%d", amin, amax, nsurf);
            } else {
                uiText("Srf: -");
            }
            /* #499: the two numbers that answer "will this airframe push its nose back
               into the flow", in the window a pilot is already looking at instead of in
               a headless --drag-log run. CLa is what one radian of angle of attack buys
               (CL*A per radian, projected on the ship's up axis, so it dips with AoA);
               SM is where that change sits, metres BEHIND the COM, + = restoring. Print
               CLa with it, always: an airframe deep in the stall droop keeps a healthy
               looking SM while its stiffness collapses, and CLa is the field that says
               so (#487's band). Outside an atmosphere both are dash -- a vacuum substep
               measures no aero, and "0.0" would read as "my wings fell off". Since
               #1106 a hull part that OPTS IN with body_lift contributes its own
               d(force)/d(alpha) here too: a lifting-body build now shows a real pair
               where it used to show only dashes, and a one-part hull shows SM 0.00
               (neutral) -- no lever to speak of, which is a fact, not a failure. The
               VAB quotes the same law with no flight at all (shipdef.h::buildStability)
               -- but only for SURFACES: it is defs-only and never reads body_lift, so
               an all-hull build dashes on the pad and flies on this pair alone. */
            if(ship->lastDragRho > 0.0) {
                uiText("CLa: %.1f m2/rad", ship->lastLiftSlope);
                if(ship->lastStaticValid) {
                    /* The word matches what the number DISPLAYS: at half a centimetre
                       the margin prints +0.00, and "(restoring)" beside +0.00 tells a
                       trimming pilot nothing. Near zero is neutral -- a symmetric
                       lifting hull with its cp at the pivot, exactly. */
                    uiText("SM:  %+.2f m %s", ship->lastStaticMargin,
                           ship->lastStaticMargin > 0.005
                               ? "(restoring)"
                               : (ship->lastStaticMargin < -0.005
                                      ? "(diverging)" : "(neutral)"));
                } else {
                    uiText("SM:  -  (slopes disagree)");
                }
            } else {
                uiText("CLa: -   SM: -");
            }
            /* #1106 (fields from #947 and #1097): the two normal-force pairs, until now
               visible only in --drag-log rows and the force overlay. SideCdA is #947's
               crossflow bill -- the fraction of each part's own shadow the axial union
               REFUSED -- and SideCp its weighted arm; BodyCdA is the hull's OWN normal
               force (body_lift parts), a force meter in the same sense q x SideCdA is,
               and BodyCp the arm those forces actually act at, force-weighted metres
               from the pivot, + = ahead of it. Since #1106 that arm is the part's
               PROJECTED CENTROID (the cached per-part cp products), not its bolt, so
               what the pilot sees is where the force really leans the nose. Zeros are
               honest zeros: an exposed hull refuses nothing, and a hull parked at zero
               AoA lifts nothing YET -- both read 0.00 rather than hiding the row. */
            /* One spelling for "this family has a lever, or it refused to measure one",
               shared by the three Arm cells below so they cannot drift apart (#560's rule
               that an absence is a dash, not a zero). Caller-owned buffers rather than a
               returned string: these run every frame the window is open. */
            auto armCell = [](char *dst, size_t n, bool valid, double m) {
                if(valid) { snprintf(dst, n, "%.2f m", m); }
                else { snprintf(dst, n, "-"); }
            };
            uiText("Arm = length the torque was bought with; - = none to measure");
            if(ship->lastDragAlphaValid) {
                /* #1388: the third number on each of these rows is that family's LEVER,
                   |torque| over its own force (both per unit q), while SideCp/BodyCp are
                   the signed STATION -- dot(r, nose), where along the nose the bill sits.
                   They are not two spellings of one length and neither bounds the other
                   (#1373, #1387): a symmetric hull prints SideCp +0.00 -- a station that
                   happens to land on the pivot -- while its family has no single line of
                   action at all, and the Arm column DASHES rather than agreeing with the
                   zero. A pilot reading only the Cp pair hears "quiet hull"; the Arm says
                   whether there was a line of action to be quiet about. uiText, not
                   ImGui::Text, so --ui-list reads the row with the value the pilot reads
                   (#601's channel) and a case can pin this pair against [drag]'s. */
                char sideArm[16], bodyArm[16];
                armCell(sideArm, sizeof sideArm, ship->lastSideArmValid, ship->lastSideArm);
                armCell(bodyArm, sizeof bodyArm, ship->lastBodyArmValid, ship->lastBodyArm);
                uiText("SideCdA: %.2f m2   SideCp: %+.2f m   SideArm: %s",
                       ship->lastSideCdA, ship->lastSideCpLever, sideArm);
                uiText("BodyCdA: %+.2f m2   BodyCp: %+.2f m   BodyArm: %s",
                       ship->lastBodyCdA, ship->lastBodyCpLever, bodyArm);
            } else {
                uiText("SideCdA: -   BodyCdA: -");
            }
            /* #455: where the airframe's FORM drag pushes -- the hull's silhouette plus
               every wing and fin's own planform bill, weighted by the CdA each pays.
               SM does not cover this half of stability: the tail fins holding a ship
               straight in a sideslip are form drag at an arm, not lift, and on a stalled
               or flat airframe they are the only restoring thing left. Sign is the other
               way round from SM because this one is measured AHEAD of the COM: negative =
               behind = restoring. */
            if(ship->lastDragAlphaValid) {
                /* Exactly 0 is not a neutral verdict: it is what the pass leaves when
                   nothing charged form drag at all, so the lever has no weight to sit
                   on either side of. Say that rather than call it diverging. */
                /* #1388: FormArm is the same family's lever (#1387), so the row that says
                   "the form drag lands 3.8 m ahead of the COM" also says what that was
                   worth in torque -- on the xr2's polar the form station is +3.77 m while
                   the lever that bought the torque is 0.113 m, and a stability argument
                   built from the station alone is off by 33x. */
                char formArm[16];
                armCell(formArm, sizeof formArm, ship->lastFormArmValid, ship->lastFormArm);
                uiText("FormCp: %+.2f m %s   FormArm: %s", ship->lastFormCpLever,
                       ship->lastFormCpLever < 0.0 ? "(restoring)"
                       : (ship->lastFormCpLever > 0.0 ? "(diverging)" : "(nothing charged)"),
                       formArm);
            } else {
                uiText("FormCp: -");
            }
            /* #694: how well this hull flies, in the one sense a glide ratio answers --
               the air's force SPLIT ABOUT THE FLOW, its component perpendicular to the
               air-relative flow over its component along it. A settled engines-off glide
               covers v/sink = that number, so a designer can read this row, put the hull
               in the air, and check it against the ground track. |L| over the bills the
               log charges gives the same figure; over the raw Cd x A product it reads ~6 %
               high, which is --drag-cd and nothing else (see the pair's comment in
               vehicle.h). And this is not a stability margin: SM and FormCp above say
               whether the hull holds a direction, this says what direction costs.
               Gate shared with --drag-log's Ld= so the two cannot drift. */
            double ld = 0.0;
            if(ship->flowLd(ld)) {
                uiText("Ld:  %.2f", ld);
            } else {
                uiText("Ld:  -  (no flow to score)");
            }
            /* #699: what the air is holding the hull up with, wings and control surfaces
               together -- so comparing this against what the hull weighs is comparing the
               right sum. The --drag-log's |L| and L_up are these same two numbers. */
            uiText("L:   %.0f N (%.0f N up)", glm::length(ship->lastLiftForce),
                   ship->lastLiftVert);
            uiText("Acc: %.1fm/s2", ship->feltAccel());
        }
    });

    // Labels abbreviated to <= 3 chars and right-padded so values line up.
    drawWin(g, W_Orbital, [&] {
        char dist_s[32];   // one buffer, reused line by line
        ImGui::Text("Bod: %s (%c)", ship->m_parent->name.c_str(),
                    ship->frame->building ? 'B'
                        : (ship->frame->isRotFrame() ? 'R' : 'I'));
        ImGui::Text("Vel: %.1fm/s", speed);
        /* Two datums in one window, on purpose: R and SMa are RADII from the
           focus (orbital elements), while ApA/PeA are HEIGHTS above the parent's
           mean sea level, because "a 100 km orbit" is what the player means. PeA
           reads negative while the periapsis is under the ground, which is the
           honest way to say "this arc comes back down". #404 is why the two never
           share a word, and #405 is why these stopped printing radii behind a
           label that says "A".
           A ship actually resting on the ground is NOT covered here: its
           elements are near-radial fiction (orbit.h, #404), so PeA reads deep
           underground and the countdowns run anyway. */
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
        /* Prg/Rtg used to end this window. The CONIC pair is gone as of the
           2026_11_06 trim: the same direction is already projected into the scene as
           a billboard (render.cpp:809-816) and prints as [orbinfo]'s prg=, so a
           degree off a text row decides nothing the marker does not already show.
           The AIR-relative pair of #498 stays, in the Game Debug window. */
    });

    // Initial size comes from o_telemetry.initial_size: content-fit would clip a 2x2 grid.
    drawWin(g, W_Telemetry, [&] {
        /* Four plots and nothing else (#1388). The aero readout that used to hang under this
           grid is in Game Debug now: a window sized for the grid cannot host text appended
           after a grid that positions its cells with SetCursorPos -- it starts below the client
           area, and ten of the block's eleven lines were never painted. AoA stays in Surface
           Info, the forces stay as F4 arrows, and the anatomy that answers "why" sits behind F1
           with the other "why" rows (#646/#649's line, not a new one). */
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
        /* #717: the frame split, stated. Hs is speed over the GROUND. Tas is speed
           through the AIR -- the magnitude of the same vector the drag law, the Mach
           gate and a jet intake answer to (Vehicle::airRelativeVel, the one behind the
           air-relative prograde marker, #498). Until now the window printed only the
           ground number while its AoA and Beta rows two lines down came from the other
           frame, so on a windy body the readouts disagreed with each other and nothing
           said which was which. Tas is 3D (it keeps the vertical term), so it is not
           Hs plus or minus the Wind row below; reconciling those three is what a pilot
           learns from flying them side by side. Dashed on the aero law's own test
           (kAoAFlowFloor) rather than printing 0.0001 for a parked hull. */
        if(view.air_dir_valid) {
            ImGui::Text("Tas: %.2fm/s", glm::length(view.air_vel));
        } else {
            ImGui::Text("Tas: -");
        }
        /* The body's own wind at THIS altitude and THIS place. Interpolated from the table
           the way the aero law interpolates it (#688), and since #767 the hull's lat/lon are
           part of the question: a row can answer for one band of the body and not for the
           ground under the ship. Ground-relative like the rows -- this is how fast the air
           crosses the ground, which is why it is not the difference between Hs and Tas (that
           difference is the wind projected onto the hull's heading, and heading is Hdg's
           business). The rising component (#767) has no row of its own here: nothing in
           utils/rss/html publishes one, so every authored table answers 0, and a permanent
           "up 0.0" on a ship's instrument is a decoration. [surfinfo] prints it anyway.
           The row is DRAWN ALWAYS (#968), dashed with the reason when the world cannot fill
           it, because every other row in this window keeps its line whether or not there is
           something to read -- a row that appears and disappears moves Lat/Lon/Hdg under it,
           and a pilot learns the window by where the numbers sit. Two different absences,
           kept apart the way the Surface Map keeps them (#726): "no air HERE" and "this
           body's file states no wind".
           What #788 fixed still stands, and is the reason the two are not one dash: the
           NUMBER only appears where there is air. The wind table has no ceiling row, so this
           same line once read "Wind: 40.0m/s E" at a hull 915 km above Kerbin's air top. A
           wind belongs to the air; above the air the answer is the dash, not the number. */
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
        /* No Prg/Rtg here: the nose's angle to the AIR-relative prograde (#498) is a
           reference-frame question -- which direction the aero law answers to -- not a
           ground readout, so it prints in the Game Debug window as Prg (air) /
           Rtg (air). [surfinfo]'s aprg= is that number and prints whether the window
           is open or not. */
        /* AoA: the AIRFRAME's angle of attack -- drag.h AeroFrame against the
           root's axes, air-relative flow against the nose, so there is none
           outside an atmosphere. Same number --drag-log prints. It is an
           attitude reading, not what any one surface feels: since #453 every
           lifting and steering part works out its own alpha from its own mount,
           and since #483 from the flow AT ITS OWN OFFSET too (a rotating body
           sweeps its surfaces through the air at w x r, worth several degrees of
           local alpha mid-swing on the shipped jet). On any airframe with
           incidence, dihedral, or a rotation under way, no single angle explains
           the forces this ship makes. */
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
            /* prg/rtg: nose to the CONIC's prograde and retrograde -- the same two
               HUD billboards, so they exist exactly where those markers do (#870). A
               hull parked where the ground does not move has a conic speed of
               contact-solver residue, so the bearing it would print is the phase of that
               residue: prg moved 90.02 -> 85.68 deg between rows one second apart on
               Kerbin's pole pad -- the 870 fixture's, since #1063 took the shipped
               one out; the state is the same, the file is not. Dashed like lan/lpe
               above and the apo_* keys below;
               vel_dir is zeroed in that case, and note that glm::angle against a zero
               vector answers 90 deg rather than NaN, so the flag is the only honest
               test. */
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
            /* The _r apsides are RADII from the focus, the _asl ones metres above
               its mean sea level (#404). An OPEN conic has no apoapsis, so the
               three apo_* keys print "-" instead of a -1 sentinel -- [orbitlog]
               drops that pair entirely, and two dumps of the same orbit must not
               disagree about what "no apoapsis" looks like. */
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
            /* aoa: the airframe's angle of attack (see the SURFACE window -- the
               attitude reading, not a per-surface one; #453 made each surface
               compute its own from its mount and #483 from the flow at its own
               offset). "-" when there is no flow to have an angle to --
               vacuum, or sitting still in air -- the same way [orbinfo] prints
               "-" for a missing apoapsis. */
            char aoa_s[32];
            const int aoa_n = ship->lastDragAlphaValid
                ? snprintf(aoa_s, sizeof aoa_s, "%.6g deg",
                           glm::degrees(ship->lastDragAlpha))
                : snprintf(aoa_s, sizeof aoa_s, "-");
            assert(aoa_n > 0 && aoa_n < (int)sizeof aoa_s);
            /* #450: beta=, the yaw-plane half of the same AeroFrame pair. Dashed one
               test stricter than aoa=: it needs the flow to have a direction AND to
               project onto the hull's yaw plane, because a flow along the hull's up
               axis has no yaw to report however fast it is (#787 -- a parked hull read
               -93, -160, +86 deg here while aoa= sat at -90.0). It keys the hull
               silhouette cache alongside aoa (#463), so a log that prints only aoa
               cannot explain the area it prints next to it; past +-75 deg that cache
               refuses the direction and answers exactly, so the dashed beta there
               costs no billing, only an honest column. */
            char beta_s[32];
            const int beta_n = ship->lastDragBetaValid
                ? snprintf(beta_s, sizeof beta_s, "%.6g deg",
                           glm::degrees(ship->lastDragBeta))
                : snprintf(beta_s, sizeof beta_s, "-");
            assert(beta_n > 0 && beta_n < (int)sizeof beta_s);
            /* #498: aprg= is the Game Debug window's Prg (air) -- nose to AIR-relative
               prograde, dashed on the same flow-floor test as aoa=/beta= for the same
               reason. [orbinfo]'s prg= is the CONIC's (that window's own Prg/Rtg row
               is gone, 2026_11_06), so the two keys together are the gap this issue is
               about: a plane flying dead on the air prints aprg near 0 (Beta 0.0 too)
               while its conic prg sits ~16 deg off. */
            char aprg_s[32];
            const int aprg_n = view.air_dir_valid
                ? snprintf(aprg_s, sizeof aprg_s, "%.6g deg",
                           glm::degrees(glm::angle(facing_dir, view.air_dir)))
                : snprintf(aprg_s, sizeof aprg_s, "-");
            assert(aprg_n > 0 && aprg_n < (int)sizeof aprg_s);
            /* #499: cla/sm are the SURFACE window's stability pair (see the
               window's own comment). Dash cla when there is no air to have a lift
               slope in, and dash sm alone when the surfaces stopped agreeing with
               each other -- the same rule drag.h::LiftSlopeSum::usable applies to
               the [drag] line's SM=, and for the same reason: quoting where the
               average of a cancelled sum landed is how #454 came to print
               Np=+15.9 m, then +121.5, then -89.7 for one skiff. */
            char cla_s[32], sm_s[32];
            const int cla_n = ship->lastDragRho > 0.0
                ? snprintf(cla_s, sizeof cla_s, "%.6g m2/rad", ship->lastLiftSlope)
                : snprintf(cla_s, sizeof cla_s, "-");
            const int sm_n = (ship->lastDragRho > 0.0 && ship->lastStaticValid)
                ? snprintf(sm_s, sizeof sm_s, "%.6g m", ship->lastStaticMargin)
                : snprintf(sm_s, sizeof sm_s, "-");
            assert(cla_n > 0 && cla_n < (int)sizeof cla_s);
            assert(sm_n > 0 && sm_n < (int)sizeof sm_s);
            /* #717: the same frame split the Surface window now prints, in the log the
               e2e corpus reads. tas= is |airRelativeVel| -- the speed the aero law
               bills -- while hs= above stays the GROUND speed, because
               flight/688-venus-wind-outruns-the-hull pins that distinction and a case
               that quoted only one of them could not tell a wind from a force.
               wind_east=/wind_north= are the body's own table interpolated at this
               hull's alt_asl, in the same local-east/local-north basis WindLevel is
               authored in, so a case can pin the row value where the hull actually is
               rather than at some height it assumes. Dashed on a body with no wind --
               a 0 there would read as "the air is calm", which is a claim the file
               never made. wind_up= (#767) is the same lookup's third component, along
               the local vertical: 0 in every table authored so far, and printed anyway
               so a case can tell "no such axis" from "an axis that answers 0".
               #788: and dashed above the air, which is the other half of that same
               honesty. A wind table's LAST row has no ceiling -- Kerbin's `alt 11000
               -> 40 m/s` reads as "40 m/s, and above that forever" -- so a hull at
               1000 km, 915 km clear of Kerbin's air top, printed a 40 m/s wind in
               vacuum while every angle on the row correctly dashed. The wind is a
               property of the air, so it takes the air's own test: airDensity
               answers 0 at or above the body's air top, which is exactly what dashes
               T=/p=/a=/Mach= on the [drag] line. */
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
    /* Walked by index because a row's "x" erases from the live list. The loop
       stops the moment a row really goes away (see `removed` below), so no index
       is reused after the erase. */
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
            // The "##rm_<name>" suffix is invisible but makes the row addressable by --ui-click.
            // Names only ever grow by decoupler labels and a " #N" dedup suffix,
            // so this never truncates; if it somehow did, two rows would share an
            // imgui id and --ui-click would report the label as ambiguous.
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
        /* Mass, produced thrust and available thrust are each a walk over every part
           and whatever is parked inside it, and this window prints all three plus the
           TWR ratios a line apart -- so they are taken once here and handed down
           (#384). Above the interactive rows on purpose: nothing in this frame can
           change the hull between here and the ratio rows. */
        const double massNow = ship->getMass();
        ImGui::Text("Mass: %.3fkg", massNow);
        /* #948: the staged plan for what is still aboard -- the same burn model the
           VAB's Staging window runs, seeded from the fuel actually in the tanks and
           the mass the parts actually carry. This used to be getDeltaV(), one ideal
           burn of everything the ship holds at the ve of the FIRST rocket in part
           order, so a mixed-Isp ship priced 69t of chemical propellant at the
           nuclear engine's Isp, and the figure ROSE when a stage separated. It is a
           plan, not a bank balance: a press drops one stage's worth and re-prices
           the rest (#952).
           Only the TOTAL goes here (#969). This window used to list the per-stage
           rows under it, capped at six with a "... N more" tail -- so a 9-stage hull
           silently lost stages 7+ and said nothing about the loss, and the rows
           duplicated the per-stage table the VAB's Staging window already draws.
           Per-stage detail belongs in a staging window of its own (#970). */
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
        /* The per-axis actuator rows -- wheels, gimbals, fins (#426, #572, #599) -- all
           live in the Game Debug window now (2026_11_05 UI pass): three rating-and-spend
           rows is anatomy, and what a pilot reads flying is whether the hull turns, which
           is the one row left here. */
        uiText("Angular rate: %.2fdeg/s",
               glm::degrees(glm::length(ship->hullAngVel())));
    });
    /* #649: SYSTEMS -- what is on, what it costs, what is refusing. The electrical
       balance moved here from the bottom of the Game Debug overlay, which is #646's fix:
       the rows were there for a player who already knew to press F1, while everyone else
       saw only the EC bar in Resources draining, and no word about why.
       The boundary with the other two stays deliberate, and each answers one question:
       Vessel Info says whether the hull is turning (Angular rate), Game Debug says what
       each channel is WORTH and what it SPENT right now -- power, air and the switches
       applied -- and this window says what is on, what it bills, and what flipping a
       switch would give up. That last question is the only place
       attitudeAuthorityHardware() is asked, and it is a different question rather than a
       different window on the same one. */
    drawWin(g, W_Systems, [&] {
        double gen = 0.0, constDraw = 0.0, charge = 0.0, capacity = 0.0;
        ship->getPower(&gen, &constDraw, &charge, &capacity);
        ImGui::Text("Power");
        /* The test powerTick itself runs (Vehicle::ecSystemPresent, mirrored for the build
           screen in #644): a hull with no generator, no constant draw and no store has no
           electrical system at all, so the sim leaves it ungated. Say that instead of
           printing a column of zeroes that reads like a fault. */
        if(!Vehicle::ecSystemPresent(gen, constDraw, capacity)) {
            uiText("No EC system -- nothing to pay, nothing to cut");
        } else {
            // Active draw: the attitude actuators, only while a command is live.
            // Since #648 that sum is what the drums DELIVERED rather than what they are
            // rated. It says "actuators" and not "wheels" because the bill follows the
            // authority the hull spends, not the part: a pod's built-in drums appear
            // here too (#596).
            const double activeDraw = ship->wheelDrawWatts();
            /* #659: the net is READ, not re-added. Until now this line computed
               gen - constDraw - activeDraw itself, which is a second arithmetic of the
               bill -- the thing #575 exists to prevent, cited in this block's own
               comment. powerTick records the rate it actually balanced on, so a term the
               sim pays without reporting (a pump, a scoop, an experiment) now shows up
               as ui/601's identity CHECK reddening rather than as a wrong number on the
               pilot's screen. The three term rows below stay their own live reads: the
               CHECK comparing them against this one is the drift detector, and it only
               works while they are independent -- which is the price of this shape, and
               worth paying because the alternative is the pilot's screen being wrong in
               silence. A stopped world still gets a fresh record (tick.cpp's
               zero-length powerTick), so "the last balance struck" is never a balance
               that was never struck. */
            const double net = ship->netPowerW();
            /* Every row below is uiText, not ImGui::Text, so the harness can read the
               figures off the screen (#601) -- which is what lets ui/601 assert the
               identity between them rather than a screenshot-sized hope. That includes
               the Status row, which pays for the channel with a style-stack push instead
               of TextColored. */
            /* Status names the door that closed instead of offering a diagnosis.
               ecPowersWheels() is the EC half of the WHEELS door, so "uncontrolled" is a
               claim this row cannot make: a hull with no EC still turns on its gimbals and
               its fins, and saying otherwise talks a pilot out of an airplane that is
               flying fine. */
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
            uiText("Const draw: %.1f W   (life support)", constDraw);
            uiText("Active:     %.1f W   (actuators, while commanding)",
                   activeDraw);
            /* #896: what a player actually needs before raising the warp dial is TIME,
               not watts -- how many hours this store lasts at this balance. `power_test`
               is 39.8 h of coasting and a Kerbin->Jool leg is hours of warp, so the
               number decides whether the transfer is survivable at all.
               It is derived from the Net row above rather than from a second balance of
               its own, so this window's hours and this window's watts cannot disagree
               (#659). It is NOT the same quantity as the VAB's `EC: at rest drains`
               line: that one estimates a build from PartDefs, at rest, and quotes
               capacity; this one reads what a flying hull's powerTick paid and quotes
               the charge that is left. The two agree only for a hull that is commanding
               nothing. The active term is zero
               while the hull coasts on rails, so a hull ALREADY at warp reads the transfer
               figure here; one that is flying quotes what it is billing, and on this
               fixture the two differ 9x -- which is what "(this balance)" is there for.
               A level or charging balance has no hours aboard, so it prints the dash the
               other readouts use (`Prg (air): -`, `Air temp: -`, the VAB's dashed aero
               pair) rather than 0.0 h or inf. The -1.0 W floor is the VAB's own
               (gameui.cpp:6436): a sub-watt drain would print "4000.0 h", which is
               arithmetically true and informationally worthless. */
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
        /* The switches are ORDERS, not forces, so flipping one while the sim is paused or
           the hull is on rails is fine -- nothing about it is a per-substep torque. Each
           closes a DOOR in the capability model (Vehicle::wheels_enabled /
           surfaces_enabled) rather than adding a case to the mixer: the group emits no
           rows, so there is no authority, no bill and no setpoint, and the laws, the slew
           budget and Vessel Info all see the same smaller answer (#425 D-2).
           What the aero door cuts is the STEERING command, not the plate: a trimmed plate
           keeps flying the hull with the switch off, because the trim walk reads parts
           rather than rows (vehicle.cpp, and Vehicle::surfaces_enabled says so too). The
           row does not yet say that -- #657/#658 hold the question of how per-vessel
           orders and a half-cut surface group should read.
           The figure beside a switch is what the group is worth if the door were OPEN --
           attitudeAuthorityHardware(), one row builder with the switches ignored, not a
           second arithmetic (#649). It has to be: a closed door makes the live answer
           zero, so a switch asked to quote what it gives up would print 0 N m.
           The third switch is the RCS ring's ATTITUDE half (#595), which is the row
           #649 could not build until there was an authority figure to put beside it.
           It buys pointing, never translation: the keys still fire the ring with the
           switch off, because that is the maneuver the player pressed for.
           This window asks the row builder a SECOND time per frame -- Vessel Info above
           asks the live model, this one asks the hardware model, and both windows open by
           default. That is deliberate (vehicle.cpp's wrappers say why a frame cache is not
           the answer) and it is on the ticket list as a perf question, not an accident. */
        const Vehicle::AttitudeAuthority hw = ship->attitudeAuthorityHardware();
        const glm::dmat3 ax = ship->attitudeBasis();
        bool wheels = ship->wheels_enabled;
        if(ImGui::Checkbox("Reaction wheels", &wheels)) { ship->wheels_enabled = wheels; }
        if(hw.wheels.empty()) {
            /* Hardware mode left only one reason an empty wheel set can mean (the row
               builder drops the enable half of the door, never the power half), so asking
               the door itself names it. The nouns match the checkbox above: a player
               reading "no drums on this hull" next to "Reaction wheels" has to be sure
               they are the same thing. */
            uiText("  %-3s  %s", ship->wheels_enabled ? "on" : "off",
                   ship->ecPowersWheels() ? "no reaction wheels on this hull"
                                          : "no EC power to spend");
        } else {
            // The state, then what the group is worth (2026_11_05 UI pass drops the
            // "at stake" gloss: the figure is the value, and where it is spent -- live,
            // per axis, in Vessel Info and Game Debug -- is the manual's sentence).
            const std::array<double, 3> hwv = actuatorRpY(hw.wheels, ax);
            uiText("  %-3s  %.0f / %.0f / %.0f N m (R/P/Y)",
                   ship->wheels_enabled ? "on" : "off", hwv[0], hwv[1], hwv[2]);
        }
        bool fins = ship->surfaces_enabled;
        if(ImGui::Checkbox("Aero surfaces", &fins)) { ship->surfaces_enabled = fins; }
        if(hw.surfaces.empty()) {
            /* Two empty answers, and the old row printed the wrong one for half the
               fleet: a hull with no plates at all (power_test, most rockets) was told it
               had "no air for them to push" while sitting in full air. hw.hasSurfaces is
               the fitting, recorded by the row builder whatever its gate decided (#649).
               Empty WITH plates is the summary row for everything that makes a plate
               worth nothing this substep -- no air at this altitude, no airspeed to make
               q, --drag-cd 0, or a rig whose push decides nothing about its axis (#495).
               It deliberately does NOT blame the switch: the hardware question ignores it.
               Naming the four apart would want a fourth readout in a window that already
               has nine rows, and none of them changes what the pilot does next. */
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
            /* The same two empties as the fins above, one level up: no pods fitted is
               a build fact (hasRcs, recorded by the row builder whatever its gate
               decided), pods with nothing to burn is a flight fact. Hardware mode asks
               for the whole ring, so this row never blames the switch -- and unlike the
               other two, an empty ring here can ALSO mean every bell levers nothing
               (one through the COM), which the figure would print as 0 N m anyway. */
            uiText("  %-3s  %s", ship->rcs_attitude_enabled ? "on" : "off",
                   hw.hasRcs ? "no hydrazine for them to burn"
                             : "no thruster pods on this hull");
        } else {
            const std::array<double, 3> hwv = actuatorRpY(hw.rcs, ax);
            uiText("  %-3s  %.0f / %.0f / %.0f N m (R/P/Y)",
                   ship->rcs_attitude_enabled ? "on" : "off", hwv[0], hwv[1], hwv[2]);
        }
        /* How much of the ring this hull may spend on POINTING (#1124) -- the dimmer
           beside the switch above, which is only ever on/off. It rides the leftover
           the translation keys leave behind (#595's priority), so the two dials
           compose instead of fighting: keys at 0 and this at 1 is a station that holds
           its heading without shoving a neighbour. Unlike the keys' dial below, this
           one DOES dim the manual stick as well as SAS -- both ask through the same
           authority rows -- which is why it sits with the switch (#425's shape) and
           not with the law settings (#678's SAS dial never touches the stick).
           The figure printed above stays undimmed on purpose: attitudeAuthorityHardware
           ignores this dial, so that row says what the ring IS worth and this slider
           says what the hull is letting it do. A dimmed ring therefore reads as a
           smaller live rcs= with rcs_hw= unchanged, and [steerlog] prints att_lim=NN%
           so the difference is diagnosable rather than mysterious.
           The NaN guard is the same shape as the keys' slider below, and it fails the
           same way worth knowing: a poisoned field SHOWS 100 % here while the sim reads
           it as zero authority (attitudeAuthorityRows' !(left > 0.0) gate), so the
           window would look fine over a dead ring. --rcs-att-frac refuses that value at
           the door (main.cpp) and save.h refuses it in a file. */
        double a = ship->rcs_attitude_frac;
        float apct = (a >= 0.0 && a <= 1.0) ? (float)a * 100.0f : 100.0f;
        if(ImGui::SliderFloat("RCS attitude limit", &apct, 0.0f, 100.0f, "%.0f %%")) {
            ship->rcs_attitude_frac = (double)std::lroundf(apct) / 100.0;
        }
        /* How hard the RCS KEYS may shove this hull (#1067). The row above prices what
           the ring is worth for POINTING; this prices what a translation key may ask of
           it -- a different door, and the label has to say so. Called "RCS thrust
           limit" it read as a cap on the ring, when the measured effect runs the other
           way: dial the keys down and pointing gets STRONGER, because the bell the keys
           no longer spend is left to the attitude walk (#595's allocator). Measured on
           rcs_box_pair under a held key: roll authority 69 -> 104 N m at 50 %.
           It is a FRACTION rather than newtons because there is no one newton figure
           to write (#1119): a hull's ceiling is per-direction -- the newtons its
           bells can bring to bear along the way being asked -- so 50 % means half of
           what this ring can do THAT way, and a newton dial would be wrong per hull
           and wrong per pair of held keys. The nozzles keep their ratings -- attitude
           authority is priced FROM those ratings (#595 learned not to scale them) --
           only rcsPlan's demand shrinks, and the hydrazine bill shrinks with it
           because flow is derived from the firing sum. 0 turns the keys off: the
           handle the game did not have, for a hull that must stop shoving its
           neighbours without stranding the pointing the switch above still buys. */
        /* The widget is spelled in PERCENT because that is the question a player asks
           ("half the push"); the field is a fraction because that is what rcsPlan
           multiplies. Worth noting for the next slider here: SliderFloat formats the
           value it is handed, so a 0..1 range wearing a "%.0f %%" format printed 0 %
           and 1 % and dragged like a two-position switch. The dial runs 0..100 and
           divides on the way in, which keeps both ends exact. The NaN guard is spelled
           the way save.h spells it because std::clamp does NOT reject NaN (both
           comparisons fail and it hands the value straight back); a broken field reads
           as full authority here rather than as a plausible-looking 0 %. */
        double f = ship->rcs_thrust_frac;
        float pct = (f >= 0.0 && f <= 1.0) ? (float)f * 100.0f : 100.0f;
        if(ImGui::SliderFloat("RCS translation limit", &pct, 0.0f, 100.0f, "%.0f %%")) {
            /* This imgui has no step argument, so the snap to whole percent lives
               here: the figure printed on the slider is the figure rcsPlan uses. */
            ship->rcs_thrust_frac = (double)std::lroundf(pct) / 100.0;
        }
        /* #1164: Alt's precision dim is a key held right now, not a setting, so it
           gets a line rather than a widget -- and the line only exists while the key
           IS held. Both sliders keep reading the hull's own dial; without this row,
           a hull that shoves a third as hard as the sliders promise has nothing on
           screen to say why (the [rcs] trace prints prec= for the same reason).
           Name the key from the slot's own bindings rather than writing "Alt": the
           row is rebindable, and a readout that names the wrong key is a readout a
           player stops trusting. Same shape as the Brakes row's key note above. */
        if(ship->precisionDim() != 1.0) {
            const auto &pd = g.binds.perSlot[(size_t)Slot::PrecisionDim];
            ImGui::TextColored(ImVec4(0.55f, 0.85f, 1.0f, 1.0f),
                               "%s held: RCS at %.0f %% of both limits above",
                               pd.empty() ? "Precision key" : bindLabel(pd[0]).c_str(),
                               ship->precisionDim() * 100.0);
        }
        /* The fourth door (#768): the nozzles. A hull whose only steering is its gimbals
           has been pointing itself with its throttle since the first shipped rocket, and
           there was no way to say otherwise -- this is that way. Like the other three it
           closes a door in the capability model rather than adding an if to the mixer:
           attitudeAuthorityRows() emits no TVC figures, gimbal.h tvcSplit therefore takes
           0 N m, and the nozzles walk back to neutral at their own gimbal_rate instead of
           sticking wherever the stick left them. Thrust itself is untouched: the throttle
           still does what the player asked.
           The figure is a DISK, not a per-axis triple: a nozzle levers nothing about the
           stack (#425), so pitch and yaw share one number and the row says so rather than
           printing a misleading 0 for roll. */
        bool tvc = ship->tvc_enabled;
        if(ImGui::Checkbox("Thrust vectoring", &tvc)) { ship->tvc_enabled = tvc; }
        if(hw.tvcTorqueAvailable <= 0.0) {
            /* The same shape as the fins and the ring: no gimballed nozzle fitted is a
               build fact (hasGimbals, recorded whatever the switch decided), and a zero
               figure with the fitting present is a FLIGHT fact -- and on a coasting rocket
               that distinction is the whole row. The caption stays neutral about which
               flight fact, because there are three and this row cannot tell them apart:
               the stage is not lit (by far the common one), a JET is lit where there is no
               air to breathe (#630 zeroes its ceiling), or the one gimballed engine levers
               nothing because it sits at the COM. The RCS row above makes the same
               compromise for the same reason, and in every case the figure the row would
               have printed is 0 N m, which is what the caption is standing in for. */
            uiText("  %-3s  %s", ship->tvc_enabled ? "on" : "off",
                   hw.hasGimbals ? "no thrust to vector with"
                                 : "no gimballed engines on this hull");
        } else {
            uiText("  %-3s  %.0f N m (pitch/yaw disk)",
                   ship->tvc_enabled ? "on" : "off", hw.tvcTorqueAvailable);
        }
        /* How fast an attitude LAW may swing this hull (#678). The rows above say what
           the actuators can lever; this says what the autopilot is allowed to ask of
           them, which is the difference between a snap and a crawl -- and on a
           hydrazine ring, between one bill and a smaller one (angular impulse is
           2*I*w_cap: linear in the ceiling, so halving it halves the bill and doubles
           the clock). Two facts live here rather than in the sim:
           * the top slot means UNLIMITED and stores 0, not 10. A top that stored its
             own number would cap every hull at 10 deg/s -- both measured uncapped peaks
             are above it (skiff 23, rcs_test 53) -- and the off state would be
             indistinguishable from a cap.
           * the floor is 0.5 deg/s. Prograde/normal are moving aims: the target itself
             drifts at ~0.17 deg/s in Kerbin LKO, so a law allowed less than that follows
             it with a permanent LAG the player reads as the autopilot being broken. The
             floor keeps the dial out of that regime instead of warning about it.
           It reaches the laws, not the stick (#425) and not kill-rot (self-limiting). */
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
        /* Alt is off the menu: the matcher ignores it as a modifier so that holding it
           leaves every plain flight key armed (#1164), so a chord written with Alt would
           be a binding that never fires -- settings_read drops the ones old files left
           behind. Reserving it is a rule about the matcher, not about where the dim is
           bound, so it still holds after a rebind below. */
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
                /* Print EVERY key the slot backs, not just the first: Next ship is
                   F6 and ']' (#1148), and a row that hides one of the two is a row a
                   player cannot trust. Bindings that differ only by which side of a
                   modifier (Toggle free camera's two shift sides) print as two
                   labels, which is the honest reading -- they ARE different keys, and
                   a binding names one concrete side. Measured, the widest join today
                   ends at x=1013 with the rebind button at x=1025, so a third binding
                   would paint over the button; SameLine does not wrap, so wrap it at
                   the column's own width instead.
                   uiText, not TextColored, so the key a player reads is a row the
                   harness can pin (#601): the bracket on this row is the whole
                   discoverability of the new binding. */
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
                /* The ## suffix is invisible to the player and is what makes the
                   row addressable: PushID gives these buttons unique imgui ids,
                   but --ui-click matches the LABEL, and every row labelled
                   "rebind" (and every "clear") was one ambiguous match each
                   (#165). slotName() is the same stable id settings.json
                   stores, so a case path cannot rot when a key is rebound. */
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
        /* The air pair (#498): the same hold against the AIR rather than the conic.
           The hint asks render.cpp's own question -- air at the COM AND an airspeed at
           least kAoAFlowFloor -- via the answer it already computed this frame, rather
           than re-spelling half of it here. A density-only test would call this row live
           on a parked hull on an air world, where the latch refuses (the [slew] row
           prints mode=air-prograde no-target) and the marker is not drawn either. */
        toggle(SlewAirPrograde, "Air prograde");
        toggle(SlewAirRetrograde, "Air retrograde");
        if(!view.air_dir_valid) {
            ImGui::TextDisabled("No air or no airspeed: the air pair has no target here.");
        }
        ImGui::Spacing();
        toggle(SlewKillRot, "Kill rotation");

        /* The mission half of the autopilot (#612). A mode hold above is one
           direction the player asked for; a mission owns the aim AND the throttle
           for a whole flight, so it gets its own window and its own name.
           One line here rather than nothing, because a flying mission is
           otherwise invisible in this window: the rows above enumerate slew
           modes by hand, and the law drives the hull through the SlewFree latch,
           which has no row to light up (#610 review).
           The checkbox only opens the window. A mission is a state of the ship,
           not of the window, so closing this does not cancel one -- unlike
           "Compute transfer" in the Target window, which does drop its plan. */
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
                /* The law follows the hull it was armed on, so naming it here is
                   the difference between "my autopilot stopped" and "yours is
                   still flying" after a ship switch (#610 review). */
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
        // This is the one resource list that a new type can miss SILENTLY -- the
        // window would just never show it -- so it is checked against the enum.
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

/* The dot that makes a roster row read as a person: each kerbal wears its own
   colour (crew.h), and a seated or parked suit is never drawn at all (issue
   #359), so these rows are where who-is-who is legible. Four places draw one
   -- the Staff Lounge, a capsule's seat rows, the rows of walkers in boarding
   range, the VAB's seat dropdown -- so all four fill and outline it the same
   way. The outline is a neutral ink rather than a darkened version of the
   fill: the fills run most of the colour wheel (crew.cpp: kKerbalHueArc), so
   a hue-matched rim would be a second colour nobody asked for. */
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

/* One watts cell, ALWAYS 9 characters: "%6.1f" plus a 2-character unit. The
   decade is chosen PER VALUE -- #644's rule, and pairing two readings under one
   unit was a real bug that printed a live 40 W as "0.0 kW" under a kW peak. The
   width is what stops the words after the number from walking as it changes
   ("14.94 kW" one frame, "14.9 kW" the next, a character left and right several
   times a second), and the mono UI font (res/fonts/DejaVuSansMono -- overridable
   with --font, see cli.h's font_path) is what makes a constant width a constant column.
   Four rungs at powers of ten, and %6.1f holds the scaled figure inside the field
   even at a rounding boundary (999.95 rounds to "1000.0", still 6 characters).
   The assert is the domain claim: past ~1e13 W the field would grow, and the worst
   this game can produce is a 7.8 km/s re-entry of a 0.5 m^2 surface, about 1e11 W
   -- a 100x margin, and a rung edit that breaks the column fails here instead of
   shipping as a wobble. */
static const double kReadSec = 0.5;    // the part window's instrument cadence (#734)

static void wattCell(double w, char *cell, bool valid = true) {
    if(!valid) {
        /* The dash keeps the field's width, and it keeps it HERE: #1058's lesson
           is that a hand-padded literal at the call site is a second, drifting
           source for the width. Same 9-char claim, same assert. (#1113/#1098) */
        snprintf(cell, 16, "%6s   ", "-");
    }
    else if(w >= 1e9) { snprintf(cell, 16, "%6.1f GW", w * 1e-9); }
    else if(w >= 1e6) { snprintf(cell, 16, "%6.1f MW", w * 1e-6); }
    else if(w >= 1e3) { snprintf(cell, 16, "%6.1f kW", w * 1e-3); }
    else { snprintf(cell, 16, "%6.1f W ", w); }
    assert(strlen(cell) == 9);
}

/* The Form row's visible-area cell width, in ONE place (#1113 review): the live
   figure and its dash are the same field, and #1098's own fix-idea dash ("----")
   was two chars short of %6.2f -- a literal dash beside a literal format is how
   that happens. */
constexpr int kFormVisCellChars = 6;
static const char kFormVisDash[] = "------";
static_assert(sizeof(kFormVisDash) - 1 == kFormVisCellChars,
              "the Form vis dash must hold the live cell's width");
/* #1105's two crossflow cells, same discipline: one constant per cell, its dash
   static_asserted to it, so a widened live cell cannot leave a short dash behind.
   That assert ties the DASH to the width; it cannot bound a VALUE, so the print
   site asserts each cell's own character count the way cdCell's does. `hides` is
   refused as a percentage (0.0..100.0 -- five chars covers the ceiling exactly);
   `side` is the part's crossflow CdA in m2, six chars to two decimals = 999.99,
   against a ship-wide SideCdA that peaks near 47 m2 on the 947 ascent. */
constexpr int kFormHideCellChars = 5;
static const char kFormHideDash[] = "-----";
static_assert(sizeof(kFormHideDash) - 1 == kFormHideCellChars,
              "the Form hides dash must hold the live cell's width");
constexpr int kFormSideCellChars = 6;
static const char kFormSideDash[] = "------";
static_assert(sizeof(kFormSideDash) - 1 == kFormSideCellChars,
              "the Form side dash must hold the live cell's width");

/* The part cards' flow and power rows, spelled ONCE (#1113 review): both blocks
   print them, live and gated-off -- four branches whose grammar must not drift
   (#1058's rule, widened from widths to whole rows). flowOk=false is the
   "no flow measured" spelling; angleOk is #732's refused frame. The peak is
   always a number: "worst billed substep since the ship last went on rails" has
   an answer even when the answer is zero -- a dash there would mean "no answer",
   which the model cannot give, and 0.0 W keeps the surface and body cards
   telling the same story. Returns snprintf's wanted length for the caller's
   buffer trip-wire. */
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

        /* The "##suffix" is a hidden ImGui window id, unique per (ship, part).
           It used to carry the Vehicle pointer, so a part window's registered
           name differed on every run: --ui-list could not be diffed and
           --ui-click had to fall back to a bare "Board" label, which any other
           window could satisfy instead. The visible prefix names the ship, and
           every path that SPAWNS a ship dedups its name (dedupVehicleName,
           vehicle.cpp:418), so the part index alone is unique.

           What is NOT enforced is name uniqueness on LOAD: the loader assigns
           the saved name verbatim (save.cpp:696) with no dedup, even though the
           same layer rejects duplicate roster names and part uids. A
           hand-authored save with two ships sharing a name (the
           save_roster_named fixture, case 212) therefore merges their part
           windows into one -- Begin(name) hashes the name, so the second ship's
           body lands inside the first window. Unreachable in play, since the
           game never writes such a save; #315. */
        char name[256];
        snprintf(name, sizeof(name), "%s > %s##%zu",
                 ship->displayName().c_str(), disp, part);
        /* Placement, every frame rather than once. Two reasons it cannot be a
           one-off:
             - the window's size is unknown until imgui has finished auto-fitting
               it (AutoFitFrames counts down from 2), so the first frames place
               against an estimate;
             - the content CHANGES after that: a Board row replaces "(no one in
               reach to board or store)", a Store row appears under it, the suit
               window grows a line per finding it carries. The window tracks its
               content (AlwaysAutoResize at the Begin below), so growing is
               exactly what it does -- and a window that was clear of its
               neighbour can grow into it, or off the bottom edge.
           Measured at 1080p: a 1-seat capsule window is ~284x300, a 6-seat one
           ~284x480, a materials pod ~280x210 -- so the estimate is the middle
           case, not the worst case; the real size takes over as soon as it is
           known, which is what keeps a 480-tall window safe without shoving
           every small window away from the mouse.
           A window whose Pos is not where we asked for it is the player's own
           (we only ever ask for askX/askY), and we stop moving it. */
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
        /* Adjacent parts pick a few tens of pixels apart, so a second part
           window lands almost exactly on the first and buries its buttons --
           the player cannot see them, let alone press them. Try the asked-for
           spot, then steps away from it, and take the first that clears every
           other part window. Each other window is measured against where it
           WILL be this frame (the spot we asked for, not last frame's Pos): two
           windows resolving in the same frame must not step into each other's
           move, which is how a one-pass layout oscillates. */
        struct Rect { float x, y, w, h; };
        /* Collected once per window per frame, not inside the candidate loop: a
           user-moved window's rect costs a name rebuild plus a
           FindWindowByName, and there are 12 candidates to test. Reused buffer --
           this pass runs every frame. */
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
                /* A window taller than the work area cannot be moved into fit --
                   place() clamps it back to the spot it is already at, and imgui
                   gives it a scrollbar instead. Asking again every frame is a
                   no-op imgui still has to pay for, so only ask when the spot
                   actually changed. */
                if(std::abs(px - win->Pos.x) > 0.5f
                   || std::abs(py - win->Pos.y) > 0.5f) {
                    ImGui::SetNextWindowPos(ImVec2(px, py), ImGuiCond_Always);
                    live.askX = px;
                    live.askY = py;
                }
            }
        }
        /* From here the body can fire a button that deletes a vehicle, and
           dropVehicleRefs -> dropPartWindowsFor erases from part_sels. An erase
           shifts what THIS index points at, so the slot can now hold another
           part's selection: that is why the body re-reads live.ship/live.part
           below and compares them against the (ship, part) it already resolved
           instead of trusting the reference. The layout fields above are the only
           fields this loop writes, and they are all written before a button can
           fire. */
        bool open = true;
            /* A successful pickup may have dropped an EARLIER part_sels entry, shifting what
               this loop indexes. */
            bool worldChanged = false;
        /* #1265: the undock button below is drawn where the port's other rows are, but the
           cut itself waits until the body is done -- it moves parts OUT of this hull's list,
           and every section under the port card indexes ship->parts[part]. */
        Part *undockHere = nullptr;
        /* AlwaysAutoResize is not cosmetic. Without it imgui auto-fits a window
           for the two frames after it opens and then FREEZES the size
           (AutoFitFrames is set once, at creation -- imgui.cpp:6748). The content
           here outgrows that first fit: a Board row for a kerbal who walks into
           reach, a Store row under it, one line per finding a suit carries. The
           overflow is not lost -- imgui gives a scrollbar (7989 gates it on
           NoScrollbar only) -- but the row starts out of view, and the layout pass
           above measures a window size that has stopped matching its content.
           Measured on the 6-seat capsule: frozen at 284x479 while the content
           grows from ~443 to ~530 px with six carried findings, so the bottom
           button waits behind a scrollbar nobody asked for. To --ui-click, which
           cannot scroll, that row does not exist at all: imgui does not register
           an item that fails its clip test.
           With the flag the window follows its content, and if the content cannot
           fit the viewport imgui clamps the auto-fit to the work area (6887) and
           the scrollbar comes back, so this is not a dead end. The cost is no
           resize grip on these popups (imgui disables it for auto-resizing
           windows, 7030); the layout pass above is what positions them. */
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
            /* THE ENGINE ANSWERING FOR ITSELF (#1207). A jet that makes nothing has
               always looked identical on this card whether it is choked past its own
               nozzle, starved by its pump, out of fuel, or standing in a sky with no
               oxidizer to burn -- four different situations, one row of zeros, and the
               only way to tell them apart was to diff two flights. These are the
               figures the drain's own jetEngine call left behind (Part::jetArmed*,
               vehicle.cpp:ApplyThrust), so the card and the fuel gauge cannot disagree,
               and the last field names the ceiling that won. Dashes until the law has
               been asked about this engine: a hull that has never opened its throttle
               has no answer, and inventing one would be a prediction, not a reading.
               The mouth row is the other half of #1207: how much of this part's own
               shadow the silhouette let the flow reach. The thrust law still meters
               against the authored mouth at free-stream density wherever the part sits,
               so a mouth reading 0% while the engine pushes is the inlet bill the ticket
               is about -- visible at last, and pinned by [drag] JetA=. */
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
            /* #497: the angle-of-attack row belongs to EVERY surface with one, not
               only to a steering part. #485 measures Part::aeroAlphaDeg/aeroQ for
               each lifting part inside the lift loop itself (free there), so before
               this the most direct way to ask "is THIS wing stalled" -- clicking the
               wing -- answered nothing, while clicking an elevator answered it. The
               deflection and trim rows stay steering-only: a wing has no travel.
               Nothing here arms new measurement (tick.cpp arms the NEUTRAL control
               surfaces, which cost a flow+frame their early-out skips); a lifting
               part's angle is already recorded whenever there is air to measure it,
               and dashes when there is not.
               TRIM (#492): the standing command this surface is held at when the
               stick is free -- what makes an airframe fly level untouched. Until now
               the only way to offset a surface was to bolt it at an angle in the ship
               def ("roll"), which is a build choice a pilot cannot reach, and which
               needs the OPPOSITE number on each half of a mirrored pair. Here the
               number means the same thing on both halves and on a canard: the law
               resolves the sign per instance (drag.h::controlCommandFrac).
               The deflection and angle rows are the point of showing this at all:
               a trim slider with no angle readout next to it is a slider into the
               void. The angle is #485's reading for THIS surface (its own mount and
               its own bit of flow), and tick.cpp arms that recording while a part
               window is open on a steering part. */
            if(def->lift_area > 0.0 || def->isControlSurface()) {
                ImGui::Separator();
                if(def->isControlSurface()) {
                    ImGui::Text("Control surface: %s",
                                controlAxisName(def->control_axis));
                    ImGui::Text("Defl: %+.1f deg",
                                glm::degrees(ship->parts[part]->controlDefl));
                } else {
                    /* The area the law bills, which the catalogue's convention makes
                       worth stating out loud (#478: a wing's is its whole planform, a
                       fin's is half its own). */
                    ImGui::Text("Lifting surface: %.2f m2", def->lift_area);
                }
                /* THE FLOW ROW AND THE WATTS ROW, held at 2 Hz (#734). Fixed cells stop
                   the words after a number from walking; this stops the NUMBER itself
                   from blurring, which it did badly in the air -- hundreds of watts per
                   substep, four significant digits of flicker. An instrument's cadence
                   because this is a thing the player READS, not steers by: the same
                   reason a real panel puts attitude and rate on a fast needle and
                   quantities, loads and temperatures on a slow digital readout. The
                   navball and the altitude tape keep the frame rate; putting THEM here is
                   how this idea gets reverted.
                   Both rows publish together, and what publishes is the WORST-LOADED
                   FRAME of the window, kept as one sample -- not four independent maxima,
                   and not the frame that happened to land on the boundary. A plain 2 Hz
                   sample ALIASES: a hull in a 3-4 Hz pitch mode (#680's turn) can read
                   steady while it is pumping, and the spike is the one thing this row
                   exists to catch. (A steam gauge averages instead, because a needle has
                   inertia; avionics show a live value and a separate peak-hold.) Keeping
                   q, Mach and AoA from that same frame is what lets the two rows be read
                   against each other rather than against each other's timing.
                   Display-side only, deliberately, and FRAME-SAMPLED: the pass stays
                   per-substep, --drag-log and [surface] keep every substep, and the peak
                   beside this number is the MODEL's, which sees every substep. This window
                   sees one sample per frame, so at 100x warp it can miss a spike the peak
                   keeps -- the peak, not this cell, is the figure of record. That is also
                   what makes a held display fair: the truth is always reconcilable below.
                   And the hold dies with its gate -- no aeroValid, no held number, and the
                   window restarts so the first valid frame publishes at once. A sticky
                   readout outlives the pass that fed it, which is #730's rails bug in a new
                   place. The state sits on the PartSel for the same reason: see game.h.
                   uiText, not ImGui::Text: like the air rows below, this IS the part's
                   observable, so a case can assert what the player reads -- the dashed
                   pair this gate prints on a card is pinned by ui/1115-a. */
                const Part *sp = ship->parts[part];
                if(sp->aeroValid) {
                    /* >=, not >: a wing at zero incidence bills nothing, and with a
                       strict greater-than the hold never seeds, so the publish below
                       would print an angle from nothing held. The maximum still wins
                       (a thinner frame is not >= a fatter one), so the worst-loaded
                       frame rule is untouched -- this only covers the interval where
                       every frame bills nothing. */
                    if(sp->aeroDragWatts >= live.holdWatts) {
                        live.holdWatts = sp->aeroDragWatts;
                        live.holdQ = sp->aeroQ;
                        live.holdMach = sp->aeroMach;
                        live.holdAlpha = sp->aeroAlphaDeg;
                        live.holdAngleOk = sp->aeroAngleValid;
                    }
                    if(ImGui::GetTime() >= live.nextRead) {
                        live.nextRead = ImGui::GetTime() + kReadSec;
                        /* Mach here is THIS surface's own (#483's flow at its mount), not
                           the ship's: a rotating airframe puts its two wings in different
                           regimes. It is load-bearing since #543 A5 -- the same number
                           corrects this surface's slope -- and since A5b it is also what
                           bills the wave drag, so when a surface's bill jumps this is the
                           row that says why.
                           The dash is #732's: this part is on the row because the air is
                           billing it, and a plate broadside to the flow has no usable lift
                           frame to quote an incidence against. Answering 0.0 deg there is
                           an invented angle -- drag.h says so outright -- while q, Mach and
                           the watts need only the flow, so they keep printing at the moment
                           this surface spends the most. */
                        /* The row's cell grammar lives in partFlowRow (widths from
                           kAlphaCellChars, the #1058 mono-column rule); the trip-wire
                           stays here at the buffer. */
                        const int row_n = partFlowRow(
                            live.flowRow, sizeof live.flowRow, "AoA",
                            live.holdAngleOk, (double)live.holdAlpha,
                            true, live.holdQ, live.holdMach);
                        assert(row_n > 0 && row_n < (int)sizeof live.flowRow);
                        /* The watts the air is taking off this surface (#730) -- its form
                           drag plus the induced price of its lift. Not a temperature: no
                           material property sits behind it, and most of these watts leave in
                           the wake. The peak is the worst substep since the ship last went
                           on rails -- the rails clear is the ONLY clear (#730: a warp rides
                           the rails, an atmosphere exit does not, which is why the peak can
                           outlive a vacuum stretch beside dashes) -- so it can only ever
                           read >= the held figure beside it. */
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
                    /* No flow to have an angle at (vacuum, or sitting still in air), so
                       every field dashes -- and the dashed pair is the SAME two rows the
                       live block publishes (row count is part of the layout; #1113
                       un-collapsed this fallback), cells spelled by the same helpers so
                       nothing reflows at the air boundary (#1058). The peak keeps its
                       number: it outlives a vacuum stretch (only rails clears it) and
                       0.0 W is its honest answer when nothing ever billed. */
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
                    /* The slider's range is not the clamp. Ctrl+click turns any slider
                       into a text box and imgui leaves typed input unclamped unless
                       AlwaysClamp is asked for (imgui.h:694); the float cast of a double
                       travel can also sit a hair above it. Both end up in the law and in
                       the save, so the value goes through PartDef::clampTrim -- the same
                       rule the ship-def loader enforces by throwing (shipdef.cpp) and the
                       save loader by clipping (save.cpp). */
                    const double limit = glm::degrees(def->max_deflection);
                    float trim = (float)ship->parts[part]->trimDeg;
                    if(ImGui::SliderFloat("Trim", &trim, -(float)limit, (float)limit,
                                          "%+.1f deg", ImGuiSliderFlags_AlwaysClamp)) {
                        ship->parts[part]->trimDeg = def->clampTrim((double)trim);
                    }
                }
            }
            // --- hull form drag (this part is body: it pays inside the ship's bill) --
            /* #1090: the union silhouette bills the whole ship at once (#463), but
               the #945 partition keeps the score by part, and #1090 carries that
               score onto the Part every billed substep, chart HITS included. This
               is the row that answers "what does this spare tank in front of the
               capsule cost, and does the capsule shelter it?": the visible CREDIT,
               not the part's own projection, is what the ship pays with, and a
               sheltered part's credit is exactly zero -- which is the same fact the
              OSP_SHIP_DUMP audit's visA column showed one flag away. Same 2 Hz
               cadence as the surface rows (#734), but the worst-frame choice is
               HULL-level (#1114): the window and its publish live on the ship
               (Vehicle::hflow), not on the PartSel the surface block uses. The
               blocks are disjoint (a part is a surface or a body, never both),
               so one window prints at most one flow row and one watts row. The
               gate mirrors the law's own skip list: no hull vertices, no row. */
            if(!isAeroSurface(def->lift_area, def->control_area)
               && ship->parts[part]->body != nullptr
               && !ship->parts[part]->body->hullVerts.empty()) {
                ImGui::Separator();
                const Part *hp = ship->parts[part];
                /* lastDragAlphaValid is the ship's own "this bill had a flow" flag;
                   onRails rides beside it because no aero pass runs there at all --
                   the form fields are zeroed for the same reason (vehicle.cpp), and
                   a live gate over dead fields is the stale-figure bug #730 caught.
                   #1113: the block took the surface block's three-row shape -- the
                   credit (Form), the hull's flow (Hull AoA / q / Mach), and the
                   watts with their peak. Dashes, never missing fields: the same
                   THREE rows print gated off, cells held at the live widths, so
                   crossing the air boundary reflows nothing (#1098's family) and a
                   peak that outlived a vacuum stretch (only rails clears it) keeps
                   printing where the live figure dashes. */
                if(ship->lastDragAlphaValid && !ship->onRails) {
                    /* #1114: ONE sample per HULL. The window, the publish tick
                       and the published figures live on the hull (Vehicle::
                       hflow), not per card: card-local holds printed two q's
                       for one hull (572 vs 455 Pa on this skiff), a ship-level
                       figure cannot have per-card windows, and a card opened
                       mid-window can never see frames that predate it. The
                       first body card drawn in a frame advances the window and
                       the publish (updFrame guard); every card, opened whenever,
                       prints the SAME published sample -- the frame the hull
                       billed hardest, WITH each part's columns of that same
                       frame, so the three rows still multiply back card by card.
                       Publishes are grid-aligned (kReadSec) and the first
                       publish of a fresh window carries only the frames the
                       ship has had a card open for -- every card quotes that
                       same partial window, so agreement never depends on when
                       a card opened. Frame-sampled on the HULL criterion, so
                       #734's warp caveat applies the same way here: one sample
                       per frame, and a sheltered part's own worst lives in its
                       peak cell, not in this card's current one. */
                    Vehicle::HullFlowPub &hf = ship->hflow;
                    const unsigned long long frame =
                        (unsigned long long)ImGui::GetFrameCount();
                    const size_t nparts = ship->parts.size();
                    if(hf.updFrame != frame) {
                        hf.updFrame = frame;
                        if(hf.winVis.size() != nparts) {
                            /* A pickup or a separation changed the hull: a
                               half-window of the OLD geometry is not a sample
                               of this one, so the WHOLE window starts over --
                               scalars included, so a stale worst flow can
                               never pair with zeroed columns. */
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
                    /* The prints below index five vectors by `part`: the swap
                       keeps them one size, and the publish (or a geometry
                       reset) has just sized them to THIS hull. Asserted rather
                       than assumed (#1114 review). */
                    assert(hf.pubVis.size() == nparts && hf.pubCdA.size() == nparts
                           && hf.pubWatts.size() == nparts
                           && hf.pubSideRefused.size() == nparts
                           && hf.pubSideCdA.size() == nparts);
                    /* The cd cell is the credit over its own area -- and a fully
                       sheltered part has neither, so it dashes rather than
                       inventing a 0.00 coefficient for air that never reached
                       it. Fixed cells for the same reason as the AoA column
                       above (#1058): a mono font makes width a column. */
                    char cdCell[6];
                    if(hf.pubVis[part] > 1e-6) {
                        const int n = snprintf(cdCell, sizeof cdCell, "%4.2f",
                                               hf.pubCdA[part] / hf.pubVis[part]);
                        /* == 4, not < 6: the row's column claim, and partCd +
                           the high-Mach wave term stay well under 10 -- if this
                           ever trips, the row's fixed cells are the thing that
                           broke, not the number. (#1113 review) */
                        assert(n > 0 && n == 4);
                    } else {
                        memcpy(cdCell, "   -", 5);
                    }
                    /* #1105's two cells, cdCell's discipline: formatted into their own
                       buffers so the assert can test the COLUMN rather than only that the
                       joined row fit -- a value that outgrows its cell shifts every column
                       to its right while snprintf still reports success. refused is a
                       fraction (visible area can never exceed a part's own projection), so
                       0.0..100.0 fits %5.1f exactly and a trip means the fraction escaped
                       the union, not that the format ran out of room. sideCdA has %6.2f =
                       999.99 m2: no single part can bill more than the ship's SideCdA=,
                       which peaks near 47 m2 on the 947 ascent (case 947-a), so the column
                       carries real headroom. */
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
                    /* "Hull AoA", deliberately not "AoA": it is the airframe's
                       measured angle -- the very one this part's union credit
                       was billed at (#463 keys the AREA to the hull flow; same
                       number --drag-log and SURFACE print) -- and a tank card
                       must not claim a part-local incidence (#732 invented
                       nothing; there is no part-local angle to print). q and
                       Mach come from the bill's own flow, lfCp at the cp
                       (#486), so the three rows multiply together:
                       drag power == drag_cd x q x |vp| x cd x vis -- all of it
                       from the published frame, which is one hull frame for
                       every card (#1114). */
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
                    /* Every field dashes, no field disappears, and the dashed row
                       count matches the live one: the old one-row Form fallback
                       reflowed the card at the air boundary (the #1098 family --
                       the surface block carried the same bug two rows up). The
                       cells come from the same helpers and constants the live rows
                       use -- kFormVisDash, kFormHideDash and kFormSideDash are
                       static_asserted to the live %*.*f widths, the watt dash is
                       wattCell's own valid spelling. The peak keeps its number
                       (0.0 W is a real answer, and on rails where it was cleared
                       the number says so plainly). Spellings and row counts pinned
                       by ui/1115-a (above the air -- the pad is windy, so it
                       prints the live trio). */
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
                /* #1265: a port that is ALREADY a joint. The U key peels the OUTERMOST seam
                   and leaves the controls where they were, so in a pre-docked pair or a
                   three-hull train there was no way to choose WHICH joint opens, nor which
                   hull the player ends up flying. This row names the joint the clicked part
                   itself forms, and the cut below follows the part: click the near port and
                   you stay put, click the far one and you get the hull that just came off. */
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
                /* A seat is this capsule's occupant (part.h): a suit Part parked
                   in it, not a Kerbal vehicle. The slot loop below iterates
                   `seats` in place rather than compacting it into a vector:
                   this window redraws every frame for every capsule, and the
                   snapshot was allocated only to count the rows and name the
                   first one (#291). A button that fires can empty a slot, but
                   each iteration re-reads its own slot, and an EVA hands the
                   suit to the kerbal it just minted, so it stays alive. */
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
                    /* The ## id is not decoration: PushID(suit) already gives each
                       row its own imgui id, but the test engine registers the
                       LABEL, so N seats registered N identical "EVA"s and no seat's
                       button could be addressed at all (#326). The suffix is hidden
                       on screen, and it names the slot a player reads top-down. */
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
                    /* A walker wears the same shade as a seated one, and
                       eva.h: profile() is what owns that identity -- the suit
                       part is the walker's root, but that is eva.h's fact to
                       keep. Same two-space indent as the seat rows, so the dot
                       costs no layout. */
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
                    /* Same reason as the seat rows: PushID(k) makes the imgui id
                       unique but the test engine registers the LABEL, so two
                       kerbals in reach drew two indistinguishable "Board"s
                       (#326). The hidden id names the kerbal, which also lets a
                       case pin WHO it let in. */
                    /* std::string rather than a fixed buffer: the roster puts no
                       limit on a name (crew.cpp:64), and a truncated hidden id
                       would put two walkers back under one label. */
                    const std::string board = "Board##board_" + k->displayName();
                    const bool boardClicked = ImGui::SmallButton(board.c_str());
                    ImGui::EndDisabled();
                    if(boardClicked) {
                        g.kerbalBoard(k, ship, part);
                        /* Boarding DELETES the walking vehicle: what survives is
                           its suit Part, now parked in the capsule as a seat
                           (part.h). So `k` is dangling from here on and nothing
                           below may read it -- the Store block right after this
                           reads k->parts, which is exactly the use-after-free
                           the ASan report named. free_ks still holds the pointer,
                           but freeKerbalsInto refills it before anything reads
                           it again. The delete also drops part-window entries for
                           the walker, which shifts this loop's vector, so stop
                           the frame here and let the windows redraw. */
                        worldChanged = true;
                        ImGui::PopID();
                        break;
                    }
                    /* Store (the dance deposit). Offered whenever this capsule can
                       take findings at all: hiding the button on a refusal would
                       leave a player holding a sample with no visible way to
                       deposit it, so the refusal is a greyed button plus the
                       reason. Inside the canReceive branch the only way
                       canMoveExperiment can still refuse is canHold -- reach was
                       established by the loop above -- so the note is exact. */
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
                                /* Addressable by WHO deposits: two walkers in
                                   reach draw two of these, and #323 asks for the
                                   name in the visible label too. The hidden id
                                   fixes the test half without deciding that copy
                                   question. */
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
                /* #1276: ground services. This is the hull-level button on the
                   capsule card, next to the other things you do to a crewed
                   hull rather than to one part. It is drawn whether or not the
                   hull is standing at a pad, like Recover in the ESC hub: the
                   rule and its reason live in Game::refuelAtPad, which answers
                   false and toasts which half failed, so the card never has to
                   re-derive "am I at an airfield" and get a different answer
                   than the instruments do. No worldChanged: a fill moves fluid,
                   not parts. */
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
                /* THE GAUGE (#665, #667): what this part reads where it is bolted,
                   whether or not anyone has run an experiment with it. WHICH half of
                   the air it reads is the family's business (experiments.json
                   "measures"), so the row follows the part rather than the code.
                   Vehicle::airReadingAt is the same read a run records, so the number
                   on screen and the number on the finding this part writes cannot
                   disagree. Kelvin first with Celsius as a gloss -- the System Atlas
                   air rows' spelling; the SI-only version lives in formatMeasurement. */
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
                        /* No air here, so there is no air temperature to read. The
                           dash is --drag-log's own spelling for this (T=-, when
                           airDensity says there is nothing), not a value: 0 K is what
                           drag.h answers for "no air", and a window that prints it as
                           a measurement claims the coldest number in the game.
                           A barometer has no such problem -- 0 kPa IS what a
                           barometer reads in a vacuum. */
                        uiText("Air temp: -");
                    }
                }
                /* The first seat on this ship (part.h): a seated kerbal is a suit
                   Part parked in a capsule, and the provenance a pod records is a
                   NAME, not a pointer. firstVehicleSeat, not vehicleSeats: this
                   is redrawn every frame the window is open, and the whole list
                   was allocated to name one runner (#291). */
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
                    /* The hidden id is the row number, for the same reason as the
                       seat rows (#326): PushID(item) gives each row its own imgui
                       id, but the test engine registers the LABEL, so two stowed
                       parts of one kind drew two indistinguishable "Drop"s. The
                       index is what a player counts down the list, and unlike
                       item->uid it is the same on every run. It is a SNAPSHOT
                       index, though: dropItem erases from the live list, so rows
                       already drawn this frame keep their pre-drop numbers and only
                       renumber next frame. */
                    char drop_id[32];
                    snprintf(drop_id, sizeof(drop_id), "Drop##drop_%zu", ii);
                    if(ImGui::SmallButton(drop_id)) {
                        g.dropItem(item);
                    }
                    ImGui::PopID();
                }
                // Free item ships in range: a Pick up button each (a crewed ship is not stowable).
                bool anyInRange = false;
                /* Walked by index because a successful "Pick up" deletes a
                   vehicle, and a delete erases it from the live list. The loop
                   stops there rather than continuing over a shifted index: the
                   window redraws next frame anyway, which is what `worldChanged`
                   is for. */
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
                    /* Named by the cargo ship, same reason as "Drop" above: two
                       free items in range drew two indistinguishable "Pick up"s.
                       Ship names are deduped on spawn (dedupVehicleName), and a
                       std::string keeps a long name from truncating onto another. */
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
        /* The undock the port card asked for, deferred to here on purpose: the cut moves
           parts out of this hull's list, so the crew/science/inventory sections above would
           have indexed ship->parts[part] against a list that just shrank. Doing it after
           the body means this frame draws once more against the old world -- which is what
           the pick-up path already does -- and undockAt drops this hull's part windows, so
           the window is gone next frame either way. */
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
   plus the screen-x reference (zero length = let OrbitMap derive the basis). Both maps
   and --map-dump go through here, so the slots cannot drift apart (#173). The normals
   come from uiRefPlane -- the same call the Inc/LAN/LPe readout and the 3D plane
   overlay build -- so the picture and the numbers cannot drift either; only the
   screen-x pin is the map's own. */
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
       OrbitMap::setPlane off its canonical branch: read the rail plane there,
       as this function always has. */
    plane_n = uiRefPlane(focusFrame,
                         hl > 1e-9 ? h / hl : glm::dvec3(0.0, 1.0, 0.0),
                         target_hat, mode).n_hat;
    /* Screen-x pinned to the focus frame's +X in every slot (#185). Unpinned, a
       focus far off the system plane pushed setPlane off its canonical branch
       onto the node line and this slot's screen-east disagreed; the Orbital slot
       has the same problem as its normal approaches the rail normal. The AN/DN
       markers are world-space points projected through px(), so they do not
       need the screen-x axis to point at the node. This is a SCREEN
       choice, not the readout's zero longitude: LAN measures from
       equator_orient * +X, where the pole leans (uiRefPlane). */
    plane_x = kFocusEast;
}

/* The map's AN/DN markers: where the drawn orbit crosses the plane the map is
   showing, so they move with the Map plane combo. Green ring = ascending (the
   orbit leaves the far side of the plane there), red = descending. Rings, not
   filled dots: the apside markers are dots on the same curve and the two must
   not read as one glyph. The hues live in constants.h because the 3D plane
   overlay marks the same two points and must not disagree. orbit.h's
   orbitNodePoints shares the HUD's node gate, so a marker here and a dashed
   LAN there cannot disagree. */
static const ImVec4 kColNodeAn(kNodeAnRgb[0], kNodeAnRgb[1], kNodeAnRgb[2], 1.0f);
static const ImVec4 kColNodeDn(kNodeDnRgb[0], kNodeDnRgb[1], kNodeDnRgb[2], 1.0f);

static void drawMapNodes(OrbitMap &map, ImDrawList *dl, const OrbitElements &o,
                         double mu) {
    /* map.n rather than the caller's plane_n: setPlane normalized it, and the
       helper's sin(inc) floor only means what the HUD's gate means for a unit
       normal. Uninitialized points stay zero, so a missed bit cannot draw a
       marker at the focus. */
    glm::dvec3 an(0.0), dn(0.0);
    const int got = orbitNodePoints(o, map.n, mu, an, dn);
    if(got & kNodeAn) {
        dl->AddCircle(map.px(an), 4.5f, ImGui::GetColorU32(kColNodeAn), 0, 1.5f);
    }
    if(got & kNodeDn) {
        dl->AddCircle(map.px(dn), 4.5f, ImGui::GetColorU32(kColNodeDn), 0, 1.5f);
    }
}

/* Fit a map view to a body and the ship orbiting it: the fit radius is the
   orbit's farthest reach -- apoapsis on an elliptic conic, the current radius
   once the conic is open (escaping, or a degenerate radial state),
   floored at the body's own radius -- and that radius is kMapFitRadiusPx
   pixels. So a low orbit opens framed on the orbit and a landed ship opens
   framed on the planet.
   Both maps call it every draw with their focus, which makes it a no-op unless
   the focus changed: a new body or a new ship refits, "Reset view" forces it.
   A framing the player has wheeled or panned is theirs to keep -- the fit is
   only the view a focus opens with, and an orbit that changes under a maneuver
   does not move the camera. */
static void fitMapView(MapState &m, TerrainBody &body, const ShipView *view,
                       bool force = false) {
    Vehicle *ship = view ? view->ship : nullptr;
    /* The elements being fitted must describe an orbit around the body the caller is
       framing, or the two maps' focus and snapshot can drift apart. Note what this
       does NOT catch: m_parent is read live, so the right hull with a conic sampled
       before its own SOI re-home passes silently. That half is safe by phase -- every
       setSoi/switchFrames caller runs in the update pass, before the snapshot is
       re-taken -- not by this check (#810). */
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
        /* The focus, fitted before the trajectory sampling below reads map_scale
           for its extent. A ship that changed SOI, or a switch to another ship,
           arrives at a zoom that fits what is actually being looked at. With no
           ship -- retired mid-frame, or a new game before its first launch -- frame
           home, which is what the Tracking copy of this window already does (#810). */
        TerrainBody *focus = ship ? ship->m_parent : g.home;
        fitMapView(g.map, *focus, &g.hud.view);
        const float avail_w = ImGui::GetContentRegionAvail().x;
        const float avail_h = ImGui::GetContentRegionAvail().y;
        const float isp = ImGui::GetStyle().ItemSpacing.y;
        const float legend_h = std::max(16.0f, ImGui::GetTextLineHeight());
        // Controls sit ABOVE the map so they stay visible when the window is short.
        // The legend row wraps, so reserve the rows it actually needs (see kMapLegend)
        // -- but not more than the window can carry. The window is user-resizable and a
        // narrow one can want more rows than it is tall; that would leave map_h at 0 and
        // ##mapnav dead, so imgui clips the overflow instead.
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
                // Each glyph is the shape the map draws for this kind, at the size the
                // legend can afford: your marker is an ink core inside a col_ship ring,
                // ships/stations/apsides/bodies are filled dots, and xfer/minor are 1 px
                // rails. A generic chip would name none of them.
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
            /* Two walks of one greedy fit: legendRowsFor above reserves the rows, the live
               cursor here draws them. The map surface's height came from the reservation,
               so if the two part company -- a per-entry widget added to one and not the
               other -- the controls slide over the map. That is #885 again at a bigger
               font, so pin it rather than trust the comment. */
            assert(drawn_rows == want_rows);
            // Map plane (half-width) + reset view.
            /* The fourth slot orients the map into the TARGET window's target
               orbit, so the map's dihedral is the plane change to it. It needs a
               target, so picking one without a target is refused rather than
               silently re-orienting the map. And the widget shows the plane the
               map is ACTUALLY in (RefPlane::mode): when a target disappears under
               the slot -- "none" in the TARGET window, or a vessel target that
               lands, escapes or leaves the SOI -- the readout falls back to the
               ecliptic and says "ecl", so the combo must not keep claiming
               "Target orbit". The choice itself survives, and comes back with the
               target. */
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

        /* Everything the map draws is clipped to the map rect. The legend and the plane
           combo sit ABOVE this in the same window, and an unclipped rail -- a 400 AU
           comet needle reaches everywhere -- painted straight over them, which is also
           why the two control rows need no opaque backing of their own. */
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

        // The atmosphere top (top() in meters above sea level) as a blue disk under the
        // orbit line, with the same min-pixel floor as the body disk.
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
        /* The lines end here: every body disc -- the star, every planet in the
           catalogue, and the focus, which now covers the ship's own conic the way it
           covers every other line -- lands as one solid layer, and the markers and
           names drawn after it stay legible. */
        labels.flushDiscs(dl);
        const ImVec2 ship_px = proj.px(orbit_pos);
        dl->AddLine(focus_px, ship_px, ink, 1.0f);
        dl->AddCircleFilled(ship_px, 5.0f, ink);
        dl->AddCircle(ship_px, 8.0f, col_ship, 0, 1.5f);
        labels.block(ship_px, 9.0f, kLabelShip);   // your marker keeps every name off
        // it except the plan and the body you are orbiting, which sits under it at
        // any planning zoom -- losing that one was costing Earth its own label.
        // Prograde (velocity) arrow.
        proj.drawArrow(dl, orbit_pos, orbit_vel, 24.0f, col_ship, 1.5f);
        // Apside markers only mean anything for a non-circular orbit.
        if(o.ecc > 1e-3) {
            if(have_peri) { proj.drawDot(dl, peri_p, 4.0f, col_apsis); }
            if(have_apo)  { proj.drawDot(dl, apo_p,  4.0f, col_apsis); }
        }
        // AN/DN against the plane this map is showing: always drawn when the
        // orbit is inclined to it, so picking "Target orbit" and reading where
        // the two curves cross is a glance, not a calculation.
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

        /* The solution belongs to the target the solve USED. xfer.target is the
           IDENTITY it was computed for, so pairing it with the live selection
           needs no row at all: clicking "none" clears the selection and the pair
           stops matching in the same frame -- which is where the old index
           pairing read xferTargets[-1] (#392).
           And it belongs to the hull it was solved FROM: this line draws the leg
           out of the CURRENT map position using the solve's departure velocity,
           so a subject mismatch is a leg from one hull's place along another
           hull's burn (#809). The windows paint before the map, so a switch made
           in the imgui pass lands here with the solve still the old one --
           select_vehicle drops it so this test never has to draw that. */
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
   Step 1 built the sampler and the ring; this is the window that reads the ring.
   Telemetry stays the debug half of #966 (F2, off the Windows panel, four
   free-running plots; its text readouts moved to Game Debug in #1388). This is the
   player's half: the flight they just flew, read as a profile rather than as a stream
   of numbers.
   Its own entry point, called after drawUIMap, because the layout anchors on the
   map: BottomLeft is taken, so the graph runs to its right along the bottom. */

/* Each visible channel stretched onto its OWN min..max, which is what lets one
   graph carry channels three decades apart in unit terms (an ascent touches
   100 km of altitude, 30 kPa of q and 2.5 km/s of v). Nothing on the AXIS turns
   0.7 back into 22 kPa, and nothing in a legend string can (kRecChans spells why);
   #990 closes it from the other side, by anchoring a readout to one sample and
   printing that sample's readings. Normalising means the ring's samples can no
   longer be plotted where they lie, hence a getter rather than a strided
   PlotLine -- and still no second buffer to drift away from the trace, which is
   recorder.h's whole rule. The range itself comes from recorder.h's recExtent, so
   the graph and its tests agree on what a channel's min/max means. */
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
    /* A NaN reading stays NaN through this, and leaves both segments that touch it
       undrawn -- the gap the trace's "-" claims, and why it happens two different ways
       is spelled out where the line is drawn. SkipNaN would do the opposite. */
    return ImPlotPoint(n.base[i].sim_t, n.lo + (v - n.mn) * n.k);
}

/* One margin, both axes: x gets 2% of the flight the ring holds, y gets 2% of the
   normalised height -- which, being normalised, is always exactly 1.0. A channel's
   own min and max land on the axis ends, so without a margin the top and bottom of
   every line draw half their width off the frame. Also the y span the readout's
   marker line runs across (#990), since that is what the pinned axis limits are. */
static constexpr double kRecMargin = 0.02;

/* The Recorder plot's frame rect, written every frame it draws and read by the
   NEXT frame's gesture test. Frame-local rather than HudState because it is pixel
   geometry of a window that may be closed, not anything the simulation or a save
   can see. */
static ImVec2 gRecFrameMin = ImVec2(0.0f, 0.0f);
static ImVec2 gRecFrameMax = ImVec2(0.0f, 0.0f);

/* Where a left press went down inside the graph, and how far the pointer has
   strayed from there since, so a release can tell a click (pin the readout) from
   the start of a pan. Frame-local like the rect above. */
static bool gRecPress = false;
static ImVec2 gRecPressPos = ImVec2(0.0f, 0.0f);
static float gRecWander = 0.0f;   // squared px, so no sqrt in the frame loop

/* One fixed colour per channel index (#990). ImPlot picks a line's colour by ITEM
   CREATION ORDER, so with the static labels kRecChans insists on, a channel
   switched off and back on reappears in a different hue: the graph's colours then
   depend on the order the player toggled things, and a readout row has nothing
   honest to colour itself with. Pinning LineColor per channel index fixes the
   legend swatch, the line and the readout row to one number.
   Hues step by the golden ratio, so table neighbours -- v and vs, dv and dv_exp,
   the four loss totals -- never land next to each other on the wheel. */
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
       buffer and the next `buf + n` would be out of range. Clamp and stop; the only
       way to reach it is 13 channels of wide readings in 512 B, and a line that runs
       out mid-flight should still print what it got rather than nothing. */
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
    /* key=value with no units, deliberately the trace file's own grammar: the units
       are for the eye in the drawn rows, and a test comparing a printed number to a
       trace row should not have to strip them. */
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
           and the chapter marks it draws over them. Asked before the controls, not
           inside the plot branch, because the Pause print below reports the marks too
           -- and a mark only means anything if it is inside the stretch the ring
           holds, which is the one part of the chapter-mark claim a test can see. */
        int idx[2], len[2];
        const int nspans = ring.spans(idx, len);
        double stage_xs[kRecMarkMax], seam_xs[kRecMarkMax];
        const int nstage = recMarks(ring, false, stage_xs, kRecMarkMax);
        const int nseam = recMarks(ring, true, seam_xs, kRecMarkMax);

        if(ImGui::Button("Start")) {
            ring.clear();
            hud.rec_pinned = false;    // a fresh recording has nothing to hold still
            /* Re-arms the run-clock baseline the RING samples carry (RecSample::t).
               It is not what the graph counts: the plot's x is RecPoint::sim_t, so
               Start empties the history without restarting the clock -- and the file
               has its own baseline (rec.started_ms), which this does not touch. */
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
               flight the picture keeps, and span= in MISSION seconds is also the only
               place the plot's x axis gets pinned now that the window opens with an
               empty ring: a window counting the file's run-clock column would print
               span=5s here, not the 4x worth of mission time the samples cover. */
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
        /* Greyed unless something is pinned, for the same reason Pause is: a control
           that only appears when it is useful is a control that cannot be found when
           it is not. It exists because the pin cannot be released by clicking the
           graph again -- with the view parked, implot's x range moves under the cursor
           between frames, so "the same spot twice" is not the same sample twice (see
           the click handler below). */
        ImGui::BeginDisabled(!hud.rec_pinned);
        if(ImGui::Button("Unpin")) {
            hud.rec_pinned = false;
            printf("[recwin] unpin\n");
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        /* Whose flight this is: the ring follows the active hull and empties when
           the selection changes (Game::select_vehicle), so naming it is the whole
           difference between "my ascent" and "some ascent". The clause after it is
           here because the y axis no longer says it: both axes are undecorated to
           buy plot, and four lines sharing a frame are only honest if something
           states that each one has its own scale (#990 puts numbers back). */
        ImGui::TextDisabled("%s: each line on its own min..max",
                            g.ship ? g.ship->name.c_str() : "(no hull)");

        /* Thirteen toggles are wider than the window, and imgui's SameLine draws
           past the right edge without complaining -- so the row is broken by hand,
           against the measured width of the next box plus its label. The label is
           the channel KEY -- the same string the graph's legend row and the trace's
           column use, so the three cannot drift. Units are nowhere on this window:
           the y axis is each channel's own min..max, so "m/s" on a toggle names a
           scale the axis does not carry, and it is what stopped the 13 labels
           fitting two rows.
           SameLine places an item after the previous one no matter what the
           estimate said, so an estimate can only break a row early -- never overlap
           two boxes. Running past the edge is the failure, and it comes from
           forgetting the inter-item gap on the way out of a row. */
        const float left = ImGui::GetCursorPosX();
        /* The frame's own width rather than the content region: the graph spans the
           full width, so the content region still carries last frame's plot and a
           row runs off the edge -- which is how the last four toggles came out
           clipped at 560 px. */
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
               would lock the x axis onto it (which is how the first version of this
               window ended up showing a graph pinned near 0,0). Held and empty is a
               different thing from recording and empty: one needs a keypress, the
               other needs a few hundred milliseconds. */
            ImGui::TextDisabled(g.rec.paused ? "(not recording - press Start)"
                                             : "(no samples yet)");
        } else if(nvis == 0) {
            ImGui::TextDisabled("(no channels on)");
        } else {
            int nempty = 0;   // visible channels the ring holds no reading for; said under the plot
            /* The plot takes everything left in the window, and that frame rect has
               to be measured BEFORE BeginPlot: after it, imgui's cursor already sits
               below the reserved area (measuring there gave a rect whose bottom was
               above its top). Saved for the NEXT frame's gesture test, which has to
               run ahead of the axis setup because any ImPlot query calls SetupLock
               (implot.cpp:2222 asserts a Setup call afterwards). The rect is a hair
               larger than implot's own plot rect -- Style.PlotPadding only, since
               neither axis reserves a gutter -- close enough for "the pilot gestured
               AT the graph", and being wrong by a few pixels only yields the fit a
               frame early. */
            ImVec2 fr0 = ImGui::GetCursorScreenPos();
            ImVec2 frs = ImGui::GetContentRegionAvail();
            gRecFrameMin = fr0;
            gRecFrameMax = ImVec2(fr0.x + frs.x, fr0.y + frs.y);
            if(ImPlot::BeginPlot("##rec", ImVec2(-1.0f, -1.0f), ImPlotFlags_NoMenus)) {
                /* The pilot took the view: a scroll or a drag, not any press, so a
                   click that goes nowhere does not steal the fit. Asked BEFORE the
                   limits below, because pinning them with ImPlotCond_Always in the
                   same frame is what swallows the gesture: IsInputLocked() reads
                   exactly that (implot_internal.h:951 IsRangeLocked -> :957
                   IsInputLocked), so a pinned axis refuses the wheel and the notch
                   is simply lost. Releasing first lets this frame pan or zoom. The
                   Fit button hands the follow back. */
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
                /* Neither axis draws a label, tick mark or tick number. The pilot
                   reads coordinates from implot's own hover text -- NoDecorations does
                   not hide that, it is gated on NoMouseText -- and only its x half
                   means anything here, since y is 0..1 of each line's own range
                   (#990). Since v1.1 the readout also survives a held drag
                   (implot.cpp:3057, where v1.0 stopped at plot.Hovered), so panning
                   the graph no longer blanks the number being panned.
                   What it buys is the graph: an axis with no label and no tick labels
                   reserves no gutter (implot.cpp:1709 PadAndDatumAxesX,
                   implot_internal.h:945 WillRender), so the plot rect is the whole
                   frame. No grid lines either, deliberately: the only vertical lines
                   in this graph should be the chapter marks below, and an unlabeled
                   grid is indistinguishable from them. NoMenus (here and on BeginPlot)
                   because a right-click menu writes axis.Flags directly, and SetupAxis
                   rewrites flags only when they differ from last frame's
                   (implot.cpp:2230) -- so an Invert or Grid Lines chosen from a menu
                   would stick for the rest of the session while this window keeps
                   handing over the same flags. Telemetry (gameui.cpp:759) keeps its
                   menus; that one is the debug surface. */
                ImPlot::SetupAxis(ImAxis_X1, nullptr, ImPlotAxisFlags_NoDecorations |
                                                         ImPlotAxisFlags_NoMenus);
                /* x spans the flight the ring holds, and it is asked for EVERY
                   frame. implot fits an axis once, on the frame the plot first
                   appears (implot.cpp:2584, CanInitFit), so a live recorder
                   otherwise locks onto however much flight the ring held when the
                   window opened: eight samples, the first two seconds of an ascent,
                   with the flight itself off the right-hand edge -- which is what
                   "the plot is stuck at 0,0" was. kRecMargin keeps the newest sample
                   off the edge of the frame. */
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
                /* South, because an East legend eats the plot's width in a window
                   this narrow. NoButtons because the checkboxes above are the
                   toggles: a second way to hide a line -- one the harness cannot
                   reach and that would not move hud.rec_chan -- is how a legend and
                   a window end up disagreeing about what is drawn. */
                ImPlot::SetupLegend(ImPlotLocation_South, ImPlotLegendFlags_NoButtons);
                /* Which channels actually got a line this frame. The readout's colour
                   swatch points at a line, so a channel that drew nothing (all-dash:
                   no flow yet, gamma under the conic floor) gets a dimmed row instead
                   of a coloured one -- a hue with nothing under it is how a swatch
                   starts a argument with the graph. */
                bool drew[kRecNumCh] = {};
                for(int i = 0; i < kRecNumCh; i++) {
                    if(!hud.rec_chan[i]) { continue; }
                    double mn = 0.0, mx = 0.0;
                    int nread = 0;
                    recExtent(ring, kRecChans[i].get, &mn, &mx, &nread);
                    if(nread == 0) {
                        /* Nothing to draw, and no line to fake: an all-dash channel
                           (aoa with no flow yet, gamma under the conic floor) has no
                           range, so a flat line would claim a reading the file
                           cannot back up. Counted and said under the plot instead --
                           the legend row cannot say it, because a label has to stay
                           static text. */
                        nempty++;
                        continue;
                    }
                    /* The KEY verbatim, and not one character of live text. ImPlot
                       hashes the whole label to identify a plot item, so a label
                       carrying min..max made a NEW item every frame: each one
                       just_created, so it took the next colormap colour -- the graph
                       changed hue mid-flight -- while the plot's item pool and
                       legend buffer grew by an entry per channel per frame for as
                       long as the window stayed open. kRecChans spells the trap;
                       #990 carries the ways to put numbers back without it. The same
                       label on both runs of a wrapped ring gives them one colour and
                       ONE legend row; it does not join them geometrically, so a
                       wrapped ring still has the one-sample gap at the wrap that
                       recorder.h names. */
                    RecNorm norm;
                    norm.get = kRecChans[i].get;
                    norm.mn = mn;
                    const double range = mx - mn;
                    /* A flat channel (throttle held at 1 through the whole ring) has
                       no range to divide by; it draws across the middle rather than
                       vanishing at the bottom, which is what a flat reading looks
                       like on every other graph. */
                    norm.lo = range > 0.0 ? 0.0 : 0.5;
                    norm.k = range > 0.0 ? 1.0 / range : 0.0;
                    ImPlotSpec spec;
                    /* Pinned to the channel's index in kRecChans rather than left to
                       implot, which colours items by CREATION order: a channel
                       switched off and back on came home in a different hue, and the
                       readout below has to put a colour on a row that the line still
                       agrees with. ImPlot's own legend swatch takes this too, so
                       toggle, legend, line and readout are one colour. */
                    spec.LineColor = recChanColor(i);
                    /* NO SkipNaN -- that is the flag which BRIDGES a dash. Both
                       segments touching a NaN sample end up invisible, by two
                       different routes: the segment INTO the dash is culled, because
                       ImMin/ImMax on ImVec2 compare with < and >=, so a NaN operand
                       takes the false branch and the cull rect collapses onto NaN
                       (implot_items.cpp:979-981, imgui_internal.h:523-524); the
                       segment OUT of the dash carries P1 = NaN, which flips both
                       comparators the other way, so that rect is ordinary and
                       PrimLine submits a quad whose four vertices are NaN. Nothing
                       rasterizes either way. SkipNaN selects
                       RendererLineStripSkip, which instead keeps P1 at the last good
                       point (implot_items.cpp:1010-1022), so the two neighbours are
                       joined by one real line across a stretch the file prints "-"
                       for. Checked against the draw list rather than the flag's name:
                       a NaN sample in the middle of five draws a 313 px segment under
                       SkipNaN and nothing visible under the default
                       (tmp/night5/probe2.cpp, re-run against both pins by
                       tmp/night5/ab_implot.sh). An Inf sample is invisible the same
                       way but is NOT culled -- it submits a quad with an infinite
                       endpoint -- and it cannot bridge either, since both touching
                       segments carry the Inf. */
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
                /* #990: the numbers. Neither axis can carry them (both are
                   undecorated to buy plot, and y is each line's own min..max), and a
                   label cannot carry them either (implot hashes the whole label --
                   kRecChans spells the trap). So a value belongs to a SAMPLE: point
                   at the graph and the window prints that sample's own readings,
                   taken from the ring through recFmtReading, which is what makes the
                   dash a dash here exactly as it is a dash in the trace. A click pins
                   them so the pointer can move away, the cursor can be parked on the
                   other monitor and the numbers still be there; the same sample again
                   lets go.
                   ImPlot's own hover readout (NoMouseText is not set) says where the
                   pointer is; it cannot say what any of the four lines is worth there,
                   because it speaks in axis units and this y axis is 0..1. */
                /* Which sample the pointer is over. NOT ImPlot::IsPlotHovered():
                   implot computes plot.Hovered in UpdateInput (implot.cpp:1935,
                   ButtonBehavior over the plot rect), which SetupFinish calls at
                   :2748 -- after the items have been submitted, so a caller reading
                   it mid-plot gets LAST frame's answer. Measured: on the frame the
                   simulated cursor first lands inside the graph, IsPlotHovered() is
                   still false (tmp/night5/probe_990f.log). The frame rect measured
                   above IS current; the wheel and drag test further up reads the same
                   rect for the same reason.
                   IsWindowHovered needs AllowWhenBlockedByActiveItem here: implot makes
                   the plot's own rect the active item while the button is held, and the
                   plain call refuses that (imgui.cpp:8591, `g.ActiveId != ref_window->MoveId`)
                   -- which is exactly the press-frame hov=1 / release-frame hov=0 the
                   first version tripped on (tmp/night5/probe_990g.log). With the flag the
                   graph stays hovered through the drag and through the release, while a
                   modal question card still wins: that is IsWindowContentHoverable's gate
                   (imgui.cpp:8588), not the ActiveId one, so a release landing on the
                   scrim pins nothing. */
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
                    /* How far the pointer travelled WHILE the button was held, not how
                       far apart its ends are: a drag out and back ends within a pixel of
                       where it started and has panned the graph all the same. */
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
                        /* A click parks the pin on the sample under the pointer,
                           including when one is already parked -- it just moves it. The
                           tidier-looking rule, "the same sample twice releases", cannot
                           work: once a scroll or drag has parked the VIEW, this window
                           stops handing implot an x range, and its own range moves
                           under the cursor between frames. Measured after one pan: two
                           clicks in the SAME pixel 600 ms apart pinned t=29.00 and then
                           t=22.00 (tmp/night5/probe_990j.log); GetPlotLimits() on those
                           two release frames read 8.70..24.30 and 9.00..32.00, a
                           different WIDTH, so the view re-fit rather than staying where
                           the pilot left it -- which is its own bug, #1006. A pin that
                           appears to refuse to let go is worse than one extra button.
                           Release is Unpin in the toolbar, greyed when there is nothing
                           to release, exactly like Pause/Resume. */
                        hud.rec_pinned = true;
                        hud.rec_pin = ring.at(hit).sim_t;
                        recPrintPin(ring, hit, hud.rec_chan);
                    }
                }
                /* A press whose release this block never saw -- the plot stopped drawing
                   in between (the window hidden, the last channel toggled off, a hull
                   change emptying the ring) -- must not survive to pin on whatever
                   release comes next, several frames and possibly a resize later. */
                if(!ImGui::IsMouseDown(ImGuiMouseButton_Left)) { gRecPress = false; }
                int sel = -1;
                if(hud.rec_pinned) {
                    sel = recNearSample(ring, hud.rec_pin);
                    /* A pin is a promise that the numbers stay while the pointer
                       moves, and the ring rolls: the pinned sample ages out (the window
                       says so below the plot), after which recNearSample hands back the
                       OLDEST sample still held -- so the "pinned" readout would change
                       by itself every second or so, and the marker would sit at the
                       wrong end of the flight. The pin is always a copy of a ring
                       sample's own sim_t, so any difference means that sample is gone. */
                    if(sel < 0 || ring.at(sel).sim_t != hud.rec_pin) {
                        hud.rec_pinned = false;
                        sel = -1;
                        printf("[recwin] unpin aged_out\n");
                    }
                } else if(overPlot) {
                    /* Clamped to the nearest sample if the pilot panned outside the
                       flight the ring holds. Honest as drawn: the head prints the
                       SAMPLE's time, not the pointer's, and the marker sits on the
                       sample -- implot's own position text is what carries the pointer. */
                    sel = recNearSample(ring, ImPlot::GetPlotMousePos().x);
                }
                if(sel >= 0) {
                    const RecPoint &pt = ring.at(sel);
                    ImDrawList *dl = ImPlot::GetPlotDrawList();
                    /* The marker is the whole argument for drawing this inside the
                       plot: it ties the numbers to a place on the graph, so a pinned
                       readout does not become a caption for something else. */
                    const ImVec2 mA = ImPlot::PlotToPixels(pt.sim_t, -kRecMargin);
                    const ImVec2 mB = ImPlot::PlotToPixels(pt.sim_t, 1.0 + kRecMargin);
                    dl->AddLine(mA, mB, hud.rec_pinned ? IM_COL32(255, 255, 255, 130)
                                                       : IM_COL32(255, 255, 255, 70), 1.0f);
                    /* Rows in table order, packed -- so the channel each row belongs
                       to travels WITH it. Drawing off the channel index instead would
                       read rowTxt slots that were never filled whenever the player has
                       some channels off, which is most of the time. */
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
                    /* Columns, because thirteen rows do not fit the height of a window
                       this short: the plot is ~230 px here and thirteen rows plus the
                       time line is ~240, so the last channel would simply be missing.
                       At most three columns: past that the box is wider than the plot,
                       which is a worse way to lose a row than a clipped one, and a plot
                       shorter than three rows is not a plot anyone reads.
                       perCol CAPS the rows in a column, not just how many columns get
                       used: dividing by ncol alone makes `shown` always equal `rows`, so
                       the "(N of M)" admission below would be unreachable and rows would
                       simply spill out of the box -- implot's own clip rect is not pushed
                       until EndPlot (implot.cpp:2925), so spilled text lands over the
                       window's own notes under the plot and wins. */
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
                    /* Widths after the head is final, and the head only sets the FIRST
                       column's floor -- measuring it into every column makes a three
                       column box some 460 px of empty space in a 560 px window. */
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
            /* A ticked channel that draws nothing is otherwise indistinguishable
               from a broken graph: the toggles say it is on, so the window says why
               it is not. */
            if(nempty > 0) {
                ImGui::TextDisabled("(%d visible channel%s had no reading in the ring)",
                                    nempty, nempty == 1 ? "" : "s");
            }
            /* The mark cap is a lie by omission if nothing says it: a hull that
               mated and separated a hundred times looks like a flight with 64
               chapter marks and no more, because the later ones were dropped. */
            if(nstage >= kRecMarkMax || nseam >= kRecMarkMax) {
                ImGui::TextDisabled("(only the first %d chapter marks are drawn)",
                                    kRecMarkMax);
            }
            /* The ring rolls. A graph that keeps looking continuous while the launch
               ages out of it is a lie by omission, and the stdout line only speaks at
               window-appearing time -- so this says it where the eye already is. */
            if(ring.count >= RecRing::Cap) {
                ImGui::TextDisabled("(the ring is full: the oldest samples age out)");
            }
        }
        /* Printed once when the window appears, so a test has something to EXPECT
           without flooding the log at frame rate: how much flight is in the
           buffer, what is drawn, and what the plot is missing. The ring is
           rolling -- at Cap the launch has aged out while the window still looks
           continuous, so say so instead of letting the graph lie by omission. */
        if(ImGui::IsWindowAppearing()) {
            const double span = ring.count > 1
                              ? ring.at(ring.count - 1).sim_t - ring.at(0).sim_t : 0.0;
            /* at=/size= because the anchor is the part of this window a test cannot
               see from a widget list: a BottomCenter window that lost its anchor
               silently becomes a centred one, and the only sign is the graph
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

/* The verdict's token and sentence are ONE table on Vehicle now (vehicle.cpp, next to the
   DockSit enum) because a second reader arrived: the world's approach ladder names the same
   refusal in --dockhud-log (#1146). Reading it through Vehicle::dockWhyToken/
   dockWhySentence is what keeps [dockwin]'s why= and [dockhud]'s why= the same word, and the
   static_assert over that table is what stops compiling when an enumerator is added. */

/* The live line's cadence, named rather than a bare 0.5: the part windows set this 2 Hz
   rule in #734 and spell it kReadSec (gameui.cpp:3830). Wall seconds, not sim seconds --
   the panel is a gauge a pilot reads, and it would be a strange gauge that went quiet at
   100x while the hulls were flying hardest. */
static constexpr double kDockReadSec = 0.5;

/* The largest square a window can hold for a figure that IS the panel: half the content
   width, or half the height left once `linesBelow` rows of text have been paid for,
   whichever is smaller. Both instrument windows ask through this -- the docking dial with
   its closing-speed row under the ring, the HSI card with nothing below it because its
   distance is drawn inside the card (#1253). Dragging either window bigger scales the
   figure and its strokes together, which is why both declare an initial_size rather than
   fitting themselves (uiwins.cpp): the size the player sees is the size of the instrument.
   The floor is in font units because GetFontSize() carries the DPI scale, as in
   ui::Options::fixed_width (ui.h); below it the figure is a smudge, so it overflows the
   window instead and imgui gives a scrollbar. */
static float instrumentRadius(float linesBelow) {
    const ImGuiStyle &st = ImGui::GetStyle();
    const float availW = ImGui::GetWindowWidth() - 2.0f * st.WindowPadding.x;
    const float lineH = ImGui::GetTextLineHeight() + st.ItemSpacing.y;
    const float roomH = ImGui::GetWindowHeight() - ImGui::GetCursorPosY()
                      - 2.0f * st.WindowPadding.y - linesBelow * lineH;
    return std::max(1.5f * ImGui::GetFontSize(), std::min(0.5f * availW, 0.5f * roomH));
}

/* One ring, one quantity's scale, mapped onto 0..1 of the dial radius. Log, because the
   approach spans decades and a linear axis cannot show the last metre and the first
   kilometre at once (the wiki's DST/CVEL bars run 10^-1..10^3 for the same reason).
   `floorV` is what sits at the centre of the dial; `decades` is what the outer ring is
   above it. At or below the floor the marker is simply at the centre. */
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

/* The approach dial (#1026), laid out like the Docking MFD: one radial grid, four rings at
   1/4, 1/2, 3/4 and 1 of the radius, and three quantities read off those same radii. The
   wiki names the two figures and the cone; the numbers on the rings come off a screenshot of
   the instrument, so where they disagree with the prose the prose wins and these scales are
   ours to change -- and #1152 changed them, because the gates moved into the last metre:
     offset   the CENTRE is captureRange/20 and the rim is 1000x that. The four grid rings
              are quarter-radii because the degree ruler needs them (rings 1..4 = 5, 10,
              15, 20 deg), so on the metre ruler they fall at 5.6x, 31.6x, 178x and 1000x
              the centre -- for the shipped 0.10 m r1 pair: centre 5 mm, rings at 2.8 cm,
              16 cm, 89 cm, 5 m. The capture ring lands at 0.43 of the radius, which is
              log10(20)/3 and not a quarter-radius; it sits between rings 1 and 2.
     drift    kDockMaxV/100 at the centre, then x10, x100 -- so the OUTER ring IS the
              speed gate: an arrow that reaches the rim is too fast to capture.
     turn     0 deg at the centre, then 5, 10, 15, 20 deg     (marked on rings 2 and 4)
   Log for the two metres-and-metres-per-second quantities because an approach spans decades;
   linear for the angle because there is nothing to compress.
   The metre ruler tracks the PAIR's capture distance, not the current range, so the grid
   does not creep while you fly it, and a 4.5 m port gets a coarser ruler than a 2 m one.
   Past the rim the markers pin to it and only their bearing means anything: this is a
   terminal-phase instrument, and the long figures are what [dockwin] prints at 2 Hz.
   THREE GATE CIRCLES, one per gate figure, each coloured by the gate's own flag:
     axisCosA's circle, on the degree scale at acos(kDockAlign) -- ring 1 while that
       constant is 5 deg. The wiki's cone is one circle for both markers, which mixes
       units; drawing the two halves separately is the one place this dial is clearer
       than the instrument it copies.
     axisCosB's circle, on the metre scale at range*sin(kDockAlign) -- "as you approach the
       dock, it gets smaller", verbatim from the wiki. SIN, not TAN: the perpendicular
       distance from this port's centre to their bore line IS range*sin(their axis error), so
       the circle and the gate agree exactly (TAN is 0.55 deg looser).
     captureRange, a ring on the metre scale for THIS pair, so the distance gate has a
       picture at all -- see the comment at its draw.
   So a green pair of axis circles IS shutAxis being open, and a green capture ring IS the
   distance gate open; the markers keep one colour each.
   The circles are told apart by STROKE, not colour (#1046) -- colour is already spent on the
   gate state, and two of them cross anyway. DASHED means the degree ruler, SOLID means the
   metre ruler. On the shipped numbers the cone circle crosses the degree circle at
   range = captureRange/20 x 10^(0.25 x 3)/sin(kDockAlign) ~ 0.32 m and crosses the capture
   ring at captureRange/sin(kDockAlign) ~ 1.15 m: every terminal approach passes through
   both, and there a half-shut gate draws two rings a pixel apart with nothing saying which
   belongs to the x and which to the +.
     x     = the rotation to command: radius = the angle in degrees, side = the key that
             closes it (right half = D, top half = W).
     +     = the translation to command: radius = how far off their bore line (the approach
             path) this port is, in metres; side = the RCS key (right = RcsRight).
     ->    = the tangential velocity, from the CENTRE, length on the drift scale. The wiki's
             cue is the whole maneuver: "move slowly so the arrow moves toward the yellow
             cross until the cross is centered".
   A marker past the outer ring pins to the rim: the bearing is still worth plotting, the
   magnitude no longer is. See the marker block for why the RADIUS comes from the gate's own
   quantity while the BEARING comes from the keys' projection.
   A drawing, not a widget: ImDrawList is hit-tested by nothing, so --ui-click cannot reach
   it, which is why the same figures go into the [dockwin] line. */
static void dockApproachDial(const Vehicle::DockRead &r) {
    // Two rows of text stay under the ring: the closing speed and its clear air.
    const float R = instrumentRadius(2.0f);
    // The dial is the whole panel now, so it sits in the middle of the window.
    ImGui::SetCursorPosX((ImGui::GetWindowWidth() - 2.0f * R) * 0.5f);
    ImGui::Dummy(ImVec2(2.0f * R, 2.0f * R));
    const ImVec2 o = ImGui::GetItemRectMin();
    const ImVec2 c(o.x + R, o.y + R);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    /* Hairlines, like the rest of the hand-drawn UI (1.0f-1.5f elsewhere in this file). A
       stroke scaled from the radius is a rope at the window's default size, and a rope
       hides the markers it is supposed to frame. */
    const float lw = 1.0f;
    const double kc = Vehicle::kDockAlign;
    const double coneRad = acosUnit(kc);
    /* The rulers (#1152). Both are pinned to the gates rather than to round numbers: the
       metre ruler's floor is a twentieth of THIS pair's capture distance -- so the capture
       ring sits at the same 0.43 of the radius whatever the port sizes -- and the drift
       ruler's rim is kDockMaxV, which makes the outer ring the speed gate's own picture.
       Neither depends on the current range, so the grid cannot creep under the pilot. */
    /* The clamp is for a port shallower than 5 cm, which nothing shipped has (the thinnest
       port depth gives captureRange 0.10). Under captureRange 0.02 the 0.43-of-the-radius
       figure in the header stops holding, because the centre stops tracking the pair. */
    const double mFloor = std::max(1e-3, r.captureRange / 20.0);
    const double mDecades = 3.0;
    const double dFloor = Vehicle::kDockMaxV / 100.0;
    /* The turn scale's rim is 20 deg, which is the MFD's mark on its outer ring. Our cone
       is 5 deg TODAY, so the gate circle below happens to sit on ring 1; if kDockAlign
       moves the circle moves with it and the ruler does not. */
    const double topRad = 20.0 / 180.0 * std::numbers::pi;
    const ImU32 openCol = IM_COL32(96, 196, 118, 235);
    const ImU32 shutCol = IM_COL32(240, 126, 116, 235);
    const ImU32 pathCol = IM_COL32(250, 232, 150, 255);   // the + : the MFD's yellow cross
    const ImU32 faintCol = IM_COL32(150, 150, 158, 230);
    for(int i = 1; i <= 4; i++) {
        dl->AddCircle(c, R * 0.25f * (float)i, IM_COL32(110, 110, 120, 160), 64, lw * 0.5f);
    }
    /* The centre cross runs out to the rim, as the MFD draws it. It is the zero that every
       marker is measured against, so a short tick in the middle is no use next to markers
       this large. */
    dl->AddLine(ImVec2(c.x - R, c.y), ImVec2(c.x + R, c.y), faintCol, lw);
    dl->AddLine(ImVec2(c.x, c.y - R), ImVec2(c.x, c.y + R), faintCol, lw);
    /* The two gate halves, compared with the gate's OWN operator (axisCos < kDockAlign at
       vehicle.cpp:5735) rather than by taking an acos and comparing angles: the round trip
       through acosUnit costs a transcendental every frame and can land on the far side of
       the constant in the last bits, which is the only kind of disagreement this panel
       promised it would not have. */
    const bool openA = r.axisCosA >= Vehicle::kDockAlign;
    const bool openB = r.axisCosB >= Vehicle::kDockAlign;
    // Their half of the gate, on the metre scale, floating at range*sin(kDockAlign).
    const double coneM = r.portRange * std::sin(coneRad);
    const float coneRU = std::min(1.0f, dialU(coneM, mFloor, mDecades));
    /* Two pixels of floor. Below range ~5.7 cm coneM falls under the ruler's centre value
       and a radius-0 circle would erase the cue at the one moment it matters most. */
    dl->AddCircle(c, std::max(2.0f, R * coneRU), openB ? openCol : shutCol, 64, lw);
    // My half of the gate, on the degree scale. The only circle on that ruler, so it is the
    // one that carries the dashed stroke: the ruler a circle belongs to has to be readable
    // without a legend, because at range ~0.32 m this and the cone circle share a radius.
    const float gateU = std::min(1.0f, (float)(coneRad / topRad));
    drawDashRing(dl, c, R * gateU, openA ? openCol : shutCol, lw);
    /* The distance gate: a ring at THIS pair's captureRange read off the metre ruler,
       coloured by the gate's own shutGap, so the ring going green IS the gate opening.
       Careful about what it does NOT mean: captureRange is the gap BETWEEN FACES, an
       along-path distance, while this ruler measures distance OFF the path. The ring is a
       marked threshold, not a boundary the + has to cross -- but the cone circle's radius
       is monotone in range, so the two crossing at range = captureRange/sin(kDockAlign)
       ~ 1.15 m is a legible "the last metres have started", which is the cue the panel was
       missing: a pair can sit with both axis circles green and both markers centred for
       tens of metres and refuse purely on distance. */
    dl->AddCircle(c, R * dialU(r.captureRange, mFloor, mDecades),
                  r.shutGap ? shutCol : openCol, 64, lw);
    /* Marker radii come from the quantity each half of the gate compares, NOT from hypot of
       the two figures the keys reach. The push and turn figures are a PROJECTION of a
       three-component error onto the two key axes, so a marker plotted on the projection can
       sit dead centred while its gate is shut -- the part it drops lies along the nose,
       which no combination of W/S/A/D or L/I closes. Measured with the target 30 deg off the
       nose and my bore 30 deg off the line: the plotted offset is 2.5 m inside a 2.59 m cone
       while the true offset is 5.0 m and the gate is shut. So the radius is the true
       magnitude and the BEARING stays the projection, because the projection is the direction
       the keys do move. Where the projection collapses while the error does not, the error
       has no reachable bearing; inventing one would be a lie, so that case draws a
       12-segment ring at the error's radius -- "this big, and not toward any key you have".
       Marker positions in key space: +x screen = the yaw-right / RcsRight side, -y = the
       pitch-up / RcsUp side (screen y runs down, the keys run up). */
    const double offTrue = r.portRange * std::sin(acosUnit(r.axisCosB));   // == |off|
    const double turnTrue = acosUnit(r.axisCosA);
    const double offProj = std::hypot(r.pushRight, r.pushUp);
    const double turnProj = std::hypot(r.turnYaw, r.turnPitch);
    const float pu = dialU(offTrue, mFloor, mDecades);
    const float tu = std::min(1.0f, (float)(turnTrue / topRad));
    /* Sizes from the MFD screenshot, not the wiki text: the x spans three quarters of the
       dial radius, the + a whole radius. Big markers make a marker that moved a fraction of
       a metre visible at a glance; one pinned out at the rim pokes past it, as in the
       screenshot. Each keeps ONE colour (x light red, + light yellow) with the gate state in
       the circles. The wiki does say the x goes white inside the cone and red outside; the
       screenshot this was matched to shows it red, and red is also this panel's shut colour,
       so that rule is deliberately not followed -- see #1026. */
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
    /* The velocity arrow starts at the centre and its length is the drift speed on a scale
       whose RIM is kDockMaxV: an arrow that reaches the outer ring is a pair the speed gate
       has already refused. Unlike the markers it IS the projection, on purpose: this is
       advice about motion the keys can counter, not a gate's verdict, so the along-nose part
       it drops is part they cannot counter either. A centred + with an arrow is not centred.
       Drawn LAST: its tail sits on the centre crosshair, so underneath it the arrow just
       disappeared. */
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

/* A point on the card. `relDeg` is a compass bearing -- 0 = north, 90 = east, equirect.h's
   basis, the one both the HUD's Hdg row and hsi::Read's landHdgDeg are written in --
   already turned by the card's own rotation, so every caller passes `bearing - heading`
   and the top of the card means the nose. Screen y runs DOWN, so 0 deg is up: x = sin,
   y = -cos. Flip that and the card shows east on the wrong side while every number inside
   it stays correct -- which is why the [hsi] line logs the resolved POINTS (crab=, latx=,
   glidy=, rollx=) and not only the bearings and fractions they were computed from: a case
   can then compare the side that got drawn against the figure it was drawn from, which is
   the only way a mirror shows up outside a screenshot. */
static ImVec2 hsiAt(const ImVec2 &c, float rad, double relDeg, double frac) {
    const double a = relDeg * (std::numbers::pi / 180.0);
    return ImVec2(c.x + rad * (float)frac * (float)std::sin(a),
                  c.y - rad * (float)frac * (float)std::cos(a));
}

/* How far the bezel's bank pointer travels, degrees of roll. Past this the pointer pins at
   the end of its scale: an attitude indicator stops being read at a steep bank (the horizon
   is gone and the compass is what you have), and a pointer that ran the full circle would
   sit back on the index at 360 and read as wings level. The scale is ruled to 60; 70 gives
   the pointer a little travel past its last tick without reaching the index. */
static constexpr double kRollLimitDeg = 70.0;

/* Where the rose's cardinal letters ride, as a fraction of the card radius. Named
   because two things have to agree on it: the letters themselves (their gate and their
   place) and the off-scale chevrons, which run out along the same axes and must stop
   short of them. */
static constexpr float kLetterFrac = 0.62f;

/* What the card actually put on screen, in the same pixels the draw calls used.
   #1253's instrument is drawn with ImDrawList, which is hit-tested by nothing, so a case
   can only see it through the [hsi] line -- and a BEARING and a SIDE are two different
   claims. Log only the bearings and fractions and a mirrored card is invisible: flip
   hsiAt()'s sin, or draw a bar at `c.x - needle * CB`, and every number stays right while
   the picture tells the pilot to bank the wrong way. So the resolved offsets are recorded
   from the same variables the AddLine/AddCircle calls were handed, and flight/1243-b and
   flight/1253-a compare them against the figures they were drawn from. `rad` is here so a
   case can also read the offsets as fractions, and check the card still fits its window. */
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

/* The card (#1253): drawn, not printed. What goes in it, and why these marks:
   rose    a compass ring at 0.86 of the radius, turning so the TOP of the card is where the
           nose points -- heading-up. The heading is the game's one compass heading,
           g.hud.view.heading (the Surface window's Hdg row, render.cpp's spin about the
           local vertical in the rotating frame). There is no second definition to draw
           with, and hsi::measure() resolves its strip in the same basis, so the needle and
           the rose cannot come from different worlds.
   roll    a scale ruled on the bezel and a pointer on it, because the card above is level
           by design and the hull's bank has to live somewhere. Sign MEASURED, not assumed:
           a hull held on the E key (Slot::RollRight) runs roll=+4.7 -> +29.0 -> +76.0 deg,
           so + is rolled right and the pointer belongs to the right of the index. flight/
           1253-a pins that end to end: the key makes roll positive, and the pointer's
           bearing and its drawn pixel offset carry the same sign.
   index   the heading mark at the top, fixed: the rose turns under it. A hull flying the
           strip's own heading has its course needle under this mark, which is the picture
           the whole instrument exists to give.
   course  the strip's LINE across the card at landHdgDeg - heading: which way a landing at
           the approached end is flown, and its reciprocal which way a landing at the other
           end is. The approached half is drawn at full weight and the other faint, since
           which end measure() chose is the fact the designation carries -- and when
           measure() says that choice is not measurable (#1287) both halves carry the same
           weight, because the fact they were carrying is the one being refused. It is a line
           through the centre, headed at neither: the head this stroke used to wear got read
           as a place, and fairly -- a stroke with an arrowhead on one end, on a compass card,
           starting at the ship's own mark, is a place pointer to the eye whatever the painter
           intends (#1286).
   place   an open lozenge -- a square set on its points -- ON the rose ring at bearDeg -
           heading, in the target billboard's green: the direction the strip LIES, which is
           not the direction a landing is flown. On a cross-country leg the two are near a
           right angle -- Heathrow -> Frankfurt, the field lying at 100.7 with the approached
           end flown at 196.6, both printed every tick by flight/1291-a -- and the card
           answered only the second while the player was asking it the first (#1286). An
           Earth leg, and the only place that gap shows: at
           KSC's lat 0.34 the two frames a bearing can be taken in sit 0.002 deg apart. Same green as the square out the window, so the two
           read as one target. Like the course line it is a fixed bearing, so it holds still
           while the hull turns and the rose comes round under it; what it never follows is
           the hull's own motion, which is the crab dot's job.
           Absent when the deck's reference point lies within hsi::kBearFloorM of the hull in
           the horizontal plane, whichever side that is -- an offset that small is not a
           direction, and the floor is the whole horizontal, so it covers being nearly AHEAD
           of the reference point as much as nearly beside it.
   bars    the localizer (vertical) and the glidescope (horizontal) inside a box at 0.30 of
           the radius, deflected FLY TO THE NEEDLE -- see the bar block -- with a dot at
           each half-scale mark so the box needs no legend.
   marks   a stack of chevrons outside the box on the side a bar is pinned to, one per
           doubling of the error past full scale (#1255) -- the mark for "the clamp is what
           you are seeing", which the box itself cannot make.
   crab    a dot on the ring at the ground track, so the gap between where the nose points
           and where the hull is going is visible. Absent below hsi::kTrackFloorMps, because
           a dot parked under the index would claim straight tracking. That track is read in
           the HULL's horizontal plane, the same one the place mark's bearing is read in
           (#1289): the rose turns at the hull, so a dot taken from the deck's plane sat
           degrees away from where the hull is actually going over the ground on a long
           mid-latitude leg, while every Kerbin case stayed green.
   DME     the distance, the one figure here that has no scale to be drawn on. Not in the
           dial: it sits in the card's bottom-left corner, off both instrument axes, so the
           bars and their off-scale marks have the axes to themselves (see the seat comment
           at the draw).
   Everything the text version printed beyond that -- the designation, the off-course
   degrees, the metres above the deck, closing and sink -- left the window and stayed in the
   [hsi] line a case reads. A card with sentences in it is what this ticket asked to stop
   being. */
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
    /* render.cpp builds both of those from vectors that become PARALLEL when the nose
       points at the local vertical: projectVecOntoPlane collapses the facing vector and
       normalize() answers NaN. A NaN into AddTriangleFilled is a triangle at NaN and a NaN
       token makes the whole [hsi] row unparseable, so a non-finite angle gets no mark and
       no number. What is NOT handled here is the state just short of that, where the
       heading is a finite number made of noise -- recorded as an issue rather than fixed by
       a threshold invented on the way to the screen. */
    const bool roseOk = std::isfinite(hdg);
    drawn.rose = roseOk;
    const ImU32 roseCol = IM_COL32(170, 175, 184, 235);
    const ImU32 faintCol = IM_COL32(120, 122, 130, 200);
    const ImU32 courseCol = IM_COL32(250, 232, 150, 255);   // the docking dial's yellow
    const ImU32 courseFaint = IM_COL32(250, 232, 150, 120); // ...the end not being flown
    /* The target's own green (constants.h's kTargetRgb255, shared with main.cpp's billboard), so
       that the square a pilot sees out the window and the lozenge on the rose are unmistakably
       the SAME thing -- the fix for #1286 is not a new idea of a mark, it is the target's mark
       moved onto the instrument. */
    const ImU32 placeCol = IM_COL32(kTargetRgb255[0], kTargetRgb255[1], kTargetRgb255[2], 255);
    const ImU32 barCol = IM_COL32(240, 242, 245, 255);
    const ImU32 shadowCol = IM_COL32(0, 0, 0, 190);
    /* One glyph measure for the whole card: the letters' gate and their centring, and the
       off-scale chevrons' stopping distance (a mark must not walk into where a letter
       sits). Both need the same text metrics, so both take them from here. */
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

    /* The compass half. Everything here is a bearing turned by the heading, so with no
       usable heading there is nothing to place: the card keeps its bezel, its deviation
       box and its bars -- those answer about the strip, not about the nose -- and loses the
       rose rather than drawing one out of noise. */
    if(roseOk) {
        /* Ticks 30 deg apart, longer at the cardinals. */
        const float roseR = R * 0.86f;
        dl->AddCircle(c, roseR, roseCol, 96, lw);
        for(int d = 0; d < 360; d += 30) {
            const double rel = (double)d - hdg;
            dl->AddLine(hsiAt(c, roseR, rel, 1.0),
                        hsiAt(c, roseR, rel, d % 90 == 0 ? 0.90 : 0.95), roseCol, lw);
        }
        /* The letters sit INSIDE the tick ends, and upright (they are labels, not part of
           the rotation). The gate is the geometry rather than a magic radius: a letter is
           centred at kLetterFrac of the card radius and the cardinal ticks stop at 0.90 of
           the rose, so it clears them when half a text line fits in the gap between. Working
           that out from CalcTextSize is what keeps it true at the ui_scale a settings.json
           can carry, which is the mistake the Docking window's rows already made (#116). */
        if(R * (0.86f * 0.90f - kLetterFrac) >= nsz.y * 0.5f) {
            static const char *const kCard[4] = {"N", "E", "S", "W"};
            for(int i = 0; i < 4; i++) {
                const ImVec2 p = hsiAt(c, R, (double)i * 90.0 - hdg, kLetterFrac);
                const ImVec2 tl(p.x - nsz.x * 0.5f, p.y - nsz.y * 0.5f);
                dl->AddText(ImVec2(tl.x + 1.0f, tl.y + 1.0f), shadowCol, kCard[i]);
                dl->AddText(tl, roseCol, kCard[i]);
            }
        }

        /* The strip's LINE, through the centre and headed at neither (#1286). Which end
           measure() chose is carried by the weight of the stroke -- full yellow toward the
           approached end, faint toward the other -- rather than by an arrowhead. The head is
           gone because it was read as a place, and fairly: on the first route anyone flies
           now it points 97 deg away from the airport. With the place marked for real, on the
           ring just below, a headed stroke is also no longer needed to say "a direction". */
        const double relCourse = h.landHdgDeg - hdg;
        if(h.endOk) {
            dl->AddLine(hsiAt(c, R, relCourse + 180.0, 0.80), c, courseFaint, lw);
            dl->AddLine(c, hsiAt(c, R, relCourse, 0.80), courseCol, lw + 0.5f);
        } else {
            /* The LINE survives -- a strip's azimuth is measurable from 650 km -- but the
               weight is the only mark left on this card that says which END measure() picked,
               and #1287 refuses that pick. Left alone it swaps halves at the abeam crossing:
               the same two pixels, one second apart, with the bright half on the far side,
               which is the "the sim changed its mind about where the runway is" the ticket was
               filed from. One stroke, both directions alike: a line headed at neither, which
               is what #1286 removed the arrowhead to be. */
            dl->AddLine(hsiAt(c, R, relCourse + 180.0, 0.80), hsiAt(c, R, relCourse, 0.80),
                        courseCol, lw);
        }

        if(h.placeOk) {
            /* The way to it: an open lozenge straddling the rose ring, at the bearing the
               deck lies. A square set on its points rather than a filled dot, because the crab
               dot just inside it is round and yellow and the two must not trade places at a
               glance -- measured at rad=204, this mark's near vertex sits 10 px from that
               dot's centre. Both half-diagonals are the same length: `side` is the along-ring
               one turned into the angle it subtends at the ring, because at a radius a length
               only exists as an angle. That is what keeps the mark the same size at every
               ui_scale and window size, which a pair of fixed degrees would not.
               It rides ON the ring because it belongs to the rose rather than to the ship, and
               its outer vertex stops 0.013 of the radius short of the index's tip (0.905) --
               about one line-width on the card these cases log, and proportionally the same
               gap at any window size. The two
               meet at top-dead-centre the moment a pilot is flying straight in at the field --
               the state flight/1243-b pins -- and that is meant to read as one line: nose,
               strip, place. Sitting on the ring also puts it across the rose's own tick at
               that bearing, and near the top of the card across a bezel roll tick; it is drawn
               after them and in a colour nothing else on the card wears, so it wins. */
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
    /* FLY TO THE NEEDLE, which is the entire reason these two bars exist: each sits on the
       side you steer TOWARD, so following it closes the error instead of doubling it. hsi's
       needle helpers hand over the signs already folded -- a hull right of the centreline
       draws its bar left of centre, a hull above the authored path draws its bar below it.
       The bar's position is computed ONCE into latX/glideY and both the AddLine and the
       [hsi] line use that, so the log says where the bar is rather than where a formula
       about the card says it should be: latx=/glidy= are offsets from the centre, and a
       mirrored draw shows up as a sign change in them while every other number holds. */
    if(h.endOk) {
        const float latX = c.x + (float)needleLat * CB;
        dl->AddLine(ImVec2(latX, c.y - CB), ImVec2(latX, c.y + CB), barCol, lw + 1.0f);
        drawn.lat = true;
        drawn.latX = (double)latX - c.x;
    } else {
        /* #1287: no measurable end, so no side. The centreline is a LINE out from the deck,
           while the bar answers which way to move OFF it, which needs an end to be off the end
           of: on a 650 km leg 0.2 deg from the strip's abeam line the two thresholds are
           closer together than hsi::kEndChoiceDeg, and this bar used to teleport between the
           box's edges 45 km into the flight -- asking for the opposite correction to the one it
           asked a second ago. Slashed with the SAME diagonal as a refused glidescope below, so
           two refused axes are one struck-out box rather than an X, and the latch goes with the
           bar for the reason #1272's comment gives. */
        g.hud.hsi_off_lat.reset();
        dl->AddLine(ImVec2(c.x - CB, c.y + CB), ImVec2(c.x + CB, c.y - CB), roseCol, lw + 1.0f);
    }
    /* glideOk already carries "a funnel is authored": hsi::Read's glideOk. endOk joins it
       because a funnel belongs to an END (#1287) -- abreast of the strip there is a 3 deg path
       and no reason to call it THAT end's.
       Honest about what the term is worth today: no hull in the shipped corpus can reach it.
       Abreast means |out| < range * sin(kEndChoiceDeg), and measure()'s `along` is |out| less the
       deck's own half, so planeReaches() is handed at most range * sin(kEndChoiceDeg) - half. Its
       floor is along > kMeasureFloorM, and its own edge is one full scale of the bar, along *
       tan(kGlideCdiDeg), against the tangent plane's stand-off of ~range^2 / 2(R+h). Those two
       meet at range ~ 2(R+h) sin(kEndChoiceDeg) tan(kGlideCdiDeg) = 731 m on Kerbin: that is where
       the reach floor and the wedge first touch, not a limit -- past it an abreast hull is left any
       along at all only if the deck is under ~50 m long, and every shipped runway is 900 m (half
       450, in res/data/ksp_launch_sites.json and earth_airfields.json). So the reach rule strikes
       this axis abreast first and mutating endOk out of this condition changes nothing a test can
       see: the family's 27 abreast rows all read funnel=outofreach. The term stays because it
       states the rule -- the bar's sentence is "metres above THIS threshold's path" -- instead of
       resting on an inequality between kGlideCdiDeg and kEndChoiceDeg, and #1285 is exactly the
       ticket that would move that inequality. */
    if(h.glideOk && h.endOk) {
        const float glideY = c.y + (float)needleGlide * CB;
        dl->AddLine(ImVec2(c.x - CB, glideY), ImVec2(c.x + CB, glideY), barCol, lw + 1.0f);
        drawn.glide = true;
        drawn.glideY = (double)glideY - c.y;
    } else {
        /* This axis has no answer, for one of three reasons: the site authors no funnel at all
           (a space-port pad -- a rocket comes down a curve, and "212 m below the 3 deg path"
           would be advice nobody authored), its funnel is a tangent plane that stopped
           reaching this hull a long way back (#1341: 653 km out over England that plane stands
           33.5 km ABOVE the ground it is over, so a hull at 8000 m read 25.6 km BELOW a
           runway, this bar pegged and four chevrons on the end of it), or the hull is abreast
           of the strip, where there is an end picked but none to name (#1287).
           hsi::kGlideCdiDeg's
           comment derives the edge -- where the plane's own error reaches one full scale of
           the bar, which on the centreline is 21 km on Kerbin and 222 km on Earth.
           Slashed corner to corner either way rather than left blank or parked mid-box: a line
           through the middle is exactly the mark a bar makes when it IS on the path, and the
           box's own edges are the same faint colour, so a faint anything in there reads as a
           ruler line. The diagonal reads as a struck-out field, which is what it is. The two
           reasons are not the same sentence to a pilot, and they are not the same token in
           [hsi] either -- funnel= says which.
           The latch goes with the bar. #1272's held answer only means something about the
           thing it was measuring, and this axis has just stopped measuring anything: without
           this reset, a stack latched while the plane still reached keeps emphasising an error
           the card has refused to draw. */
        g.hud.hsi_off_glide.reset();
        dl->AddLine(ImVec2(c.x - CB, c.y + CB), ImVec2(c.x + CB, c.y - CB), roseCol, lw + 1.0f);
    }
    /* Past the edge (#1255). The box IS the ruler, which is the right design until a needle
       is more than full scale off: then 2 deg and 63 deg are the same picture, a bar on the
       box's own edge, and the card cannot tell a pilot who is one correction away from one
       who is not landing here this pass. A real instrument pegs the needle and shows a flag;
       this draws N chevrons OUTSIDE the box on the side the bar is pinned to -- outward, so
       it reads "still that way", which is the same direction FLY TO THE NEEDLE asks for.
       The count is one per doubling of the error past full scale (hsi::chevronCount), so the
       mark grows with the error instead of saying only that there is one. It is the bar's
       own colour so it belongs to the bar and not to the box.
       Only the clamped case gets chevrons: at exactly full scale the bar is honestly on the
       edge, and a mark for that would be a mark for the ruler itself.
       The apex of chevron i sits cg + i * pitch out of the box edge, at a pitch of 2*ca so
       consecutive marks keep a wing of air between them; the outermost apex is what [hsi]
       logs, so a case can pin the extent of the mark rather than just that it exists.
       The STACK IS CAPPED BY WHAT FITS, not only by the law's number. Both axes run the
       marks out along the rose's own axes, and the cardinal letters ride at kLetterFrac of
       the radius, so a mark past that reads as part of the rose -- measured at rad=204, a
       fifth chevron's apex lands 2 px from a letter. hsi::chevronCount already caps at four
       because four is what fits at the shipped size; this cap is what keeps the promise when
       the player drags the window smaller, where fewer still fit.
       The STANDOFF is floored on the pen, not on the card. CB shrinks when the player drags
       the window while lw does not, so a fraction-only gap closes up and the mark stops being
       a separate thing -- measured at rad=38 (CB=11), a 0.16/0.10 pair puts the chevron's
       near wing 0.4 px inside the box's own line, and box + pegged bar + mark read as one
       2 px column. 2.5 px of edge-to-edge distance is 1.5 of line half-widths plus a px of
       air, which is the smallest thing that still looks like two marks; at the shipped size
       (CB=61) the fraction wins and nothing changes. */
    const float ca = CB * 0.10f, cg = std::max(CB * 0.16f, ca + 2.5f);
    const float pitch = 2.0f * ca;
    const int room = 1 + (int)((R * kLetterFrac - std::max(nsz.x, nsz.y) * 0.5f - 1.0f
                                - CB - cg) / pitch);
    /* The counts come from the game's latched OffScale (#1272) rather than from
       hsi::chevronCount directly: past full scale the mark comes out and lets go a
       tenth back inside it, so a pilot hand-flying the line gets a steady mark instead
       of one that blinks at the control loop's period. `room` still caps what fits. */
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

    /* The hull's own mark, drawn LAST: every needle here says where the strip is RELATIVE
       to this mark, so nothing may sit on top of it. Fixed to the screen -- the rose
       turning under it is what shows the heading, and the bezel pointer is what shows the
       bank. */
    const float aw = R * 0.20f, ad = R * 0.055f;
    dl->AddLine(ImVec2(c.x - aw, c.y), ImVec2(c.x + aw, c.y), barCol, lw + 1.0f);
    dl->AddLine(ImVec2(c.x - aw, c.y), ImVec2(c.x - aw, c.y + ad), barCol, lw + 1.0f);
    dl->AddLine(ImVec2(c.x + aw, c.y), ImVec2(c.x + aw, c.y + ad), barCol, lw + 1.0f);
    dl->AddLine(ImVec2(c.x, c.y - aw * 0.7f), ImVec2(c.x, c.y + aw * 0.6f), barCol, lw + 1.0f);

    /* The distance, the one figure that cannot be drawn to scale.
       Where it sits is not free. Bottom-centre, where an HSI puts it, is on the
       glidescope's own axis, and the off-scale chevrons run OUT along that axis from the
       box's edge -- measured at rad=204 a stack of marks reaches 108 px below the centre
       while a bottom-centre number starts at 92, so the number sat inside the stack and,
       being drawn last, ate it. A diagonal seat is no better: the cardinal letters ride at
       kLetterFrac of the radius and TURN with the rose, so a fixed diagonal meets one of
       them a quarter of the time, and at 0.62 there is no radius inside the dial that is
       clear of both the box's corner and the letters' band -- 27 px of gap for a 55 px
       number. So the number leaves the dial: it sits in the card's bottom-left corner,
       outside the bezel, which is the one part of the card no needle, mark or letter ever
       enters. The stacks are capped short of the letters, so they cannot reach it either.
       What this does NOT hold at is a card so small the number's own line does not fit
       between the box's bottom edge and the square's -- under about rad=24, where
       instrumentRadius()'s own floor says the figure is a smudge and imgui has already
       given the window a scrollbar. Recorded as #1273 rather than fixed by a fudge.
       Drawn with a dark copy underneath, the same trick the map's site labels use: AddText
       has no outline. */
    /* The larger of the straight line and the ground distance (#1285): the chord on every
       approach, which is what this corner has always printed, and the map's figure on a leg
       long enough for the line to run under the planet -- Heathrow -> Sydney reads 17.0 Mm
       here rather than the 12.4 Mm of chord under the Atlantic. The ETA below divides this
       same figure by the rate along it.
       The string goes into HsiDrawn and out on the [hsi] row, the way etaTxt does: this is
       the corner's painted text, so a case can hold the PAINTED figure to the row's numbers
       instead of only the arithmetic behind it. */
    fmt_dist(hsi::shownRangeM(h), drawn.distTxt, sizeof drawn.distTxt);
    drawn.distOk = true;
    const ImVec2 ds = ImGui::CalcTextSize(drawn.distTxt);
    const ImVec2 dp(o.x + 2.0f, o.y + 2.0f * R - 2.0f - ds.y);
    dl->AddText(ImVec2(dp.x + 1.0f, dp.y + 1.0f), shadowCol, drawn.distTxt);
    dl->AddText(dp, barCol, drawn.distTxt);

    /* The ETA, in the card's other free corner (#1347), asked exactly the way the ticket
       asks it: the distance the corner to its left already prints, over the rate that
       distance is shrinking. Nothing about the flight is predicted -- no descent profile,
       no turn, no throttle -- because a card that knows one speed and one range can say
       "if this keeps up" and nothing more honest than that.
       The seat is the one the distance proved empty: outside the bezel, where no needle,
       mark or turning cardinal letter ever goes. It is right-aligned on the distance's own
       baseline so the two read as a line of figures rather than as two notes.
       The clock time, not the span: the player already has a clock on screen, and "at
       07:21" is read off it directly, while "5h 23m" is the same answer with the addition
       left to do by hand. fmt_cal_duration remains the right spelling when the question
       is how LONG. A week is as far ahead as that says anything (kEtaMaxDays): a time of
       day landing next week is an hour attached to a date the corner cannot carry.
       When there is no estimate -- not closing, closing under hsi::kTrackFloorMps, or a
       leg too long for a clock time -- the corner says -- rather than going blank. Not
       closing is the state a pilot most looks here for, and a corner that appears and
       vanishes makes the pair read as unstable.
       The two strings share the card's bottom edge, so at a size where they would overlap
       the ETA is the one that stays off -- the distance is the older figure and the card is
       unreadable without it. That is the one case where the corner is blank rather than "--",
       and it happens only inside the band #1273 already records for the distance itself,
       where instrumentRadius()'s floor has made the whole figure a smudge. [hsi] does not
       name which refusal ran -- eta_at= dashes for all three -- but it separates them
       halfway: eta= carries the estimate whenever there was one, so a dashed eta= is the
       "not closing" case on its own.
       Home's calendar, like the HUD's clock row: the number has to agree with the clock
       the player is reading it against. */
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

/* The HSI window (#1243, its own window since #1253): an instrument rather than a readout.
   Every figure comes out of hsi::measure() -- the one pure answer that tests/test_hsi.cpp
   pins -- so what a pilot sees cannot disagree with what a case asserts, the way #1026 made
   the dock gate and the Docking dial agree. Even the two needle scales are applied there
   rather than here (hsi::needleLat/needleGlide), because a draw call is out of reach of a
   unit test and kGlideCdiDeg's whole job is to NOT be kGlideDeg. There is no landing rule
   yet for the scales to disagree with -- they describe the instrument, not the world. */
static void drawHsiBlock(Game &g, Vehicle *a, StaticBuilding *nav) {
    const hsi::Read h = hsi::situation(a, nav, g.time);
    /* Named like the docking panel names its pair: the active hull changes under this
       window (the ship list, a dock, a split) and a panel of bare figures would be
       describing whichever hull it is drawing rather than the one the player picked.
       Beyond this row and the distance inside the card the window says nothing in words:
       the two deviations ARE the readout now (#1253). */
    uiText("%s -> %s", a->displayName().c_str(),
           nav ? nav->display_name.c_str() : "(no ground target)");
    /* The needles come out of hsi.h rather than out of arithmetic here: its needleLat/
       needleGlide carry the two scales and the FLY TO THE NEEDLE sign folding, and a draw
       call in this file is out of reach of tests/test_hsi.cpp. With the deflection here,
       kGlideCdiDeg could go back to being kGlideDeg and no test would notice. */
    const double needleLat = hsi::needleLat(h);
    const double needleGlide = hsi::needleGlide(h);
    /* #1272: the off-scale marks hold their answer across frames (hsi.h::OffScale), and
       a held answer only means something about the thing it was measuring. So the latch
       belongs to this nav target: point the card at another strip -- or lose the reading
       and pick the same strip back up -- and the previous approach's "off scale" is not
       this one's news, so the marks start clean and earn their way out again. */
    if(g.hud.hsi_off_nav != nav || h.why != hsi::Read::Measured) {
        g.hud.hsi_off_nav = nav;
        g.hud.hsi_off_lat.reset();
        g.hud.hsi_off_glide.reset();
    }
    HsiDrawn drawn;
    if(h.why != hsi::Read::Measured) {
        /* A refusal in words, because an empty panel reads as a broken panel and a card
           parked at its defaults would read as a centred approach -- which is the one
           thing a pilot could act on by mistake. */
        uiText("%s", hsi::whySentence(h.why));
    } else {
        drawn = drawHsiCard(g, h, needleLat, needleGlide);
    }
    /* The same 2 Hz instrument cadence the docking panel prints on (#734), and the same
       reason: this is a gauge, so a per-frame print is a log nobody reads, and a printed
       line is the only way a case can EXPECT a number a pilot actually saw. Only while
       the window is open, which is a choice the player made, and only under --hsi-log,
       which is the player's second choice: this row carries no text the window already
       shows (the card is drawn, and #1253 took the sentences out of it), so unlike the
       docking panel's row it is a witness rather than an echo, and a console does not
       need one. at=/size= is the anchor pin (#1026); the width gate keeps a pre-anchor
       placeholder rect out of it. */
    if(g.args.hsi_log
       && ImGui::GetTime() >= g.hud.hsi_next_read
       && ImGui::GetWindowSize().x > 64.0f) {
        g.hud.hsi_next_read = ImGui::GetTime() + kDockReadSec;
        const ImVec2 wp = ImGui::GetWindowPos();
        const ImVec2 wsz = ImGui::GetWindowSize();
        /* track= prints only when there IS a ground track, so a case that reads it
           against a parked hull sees the row without the field rather than a number
           nobody was told (the aprg=/aoa= dash convention, kept as an absent key
           because there is no dash on a figure that was never drawn). It is the error
           against the strip's extension; trk= beside it is the SAME track as a bearing
           in the rose's own basis, because the card plots the crab dot at a bearing and
           not at an offset from a line it does not draw. That basis is the HULL's
           horizontal plane, like bear= (#1289); track= is that track against landHdg,
           which stays the strip's own heading, so at cross-country range the two differ by
           meridian convergence and a case should read track= as a navigation figure rather
           than as sideslip.
           viewhdg=/roll= are the two angles the card is rotated by -- the game's compass
           heading and the hull's bank. They dash instead of printing nan: both come out of
           vectors that turn parallel when the nose points at the local vertical (see
           drawHsiCard), and a nan token would drop the whole row from the case parser.
           Everything from cdil= on is the CARD rather than the strip. cdil=/cdig= are the
           two needles in fractions of the deviation box's half-width (so +-1 is the bar on
           the edge of its box, signed by FLY TO THE NEEDLE: + = right of / below centre),
           which is where the scales kCourseDeg and kGlideCdiDeg show up. ctr=/rad= are
           where the card landed and how big it is, and latx=/glidy=/rollx=/crab= are those
           same marks as the PIXELS actually drawn, offset from that centre: logged from the
           variables handed to the draw calls, so a mirrored bar or a flipped hsiAt() moves
           these and nothing else. oslax=/osgly= are the off-scale chevrons' outermost
           apexes (#1255), same origin, and osln=/osgn= how many chevrons went up: dashed
           when no chevron was drawn, and otherwise a pixel that has to sit OUTSIDE the
           deviation box -- cdil= reads +-1 for an honest full-scale deflection as well, so
           these two are the only way to tell "on the edge" from "past the edge", and the
           only way to catch a mark that drifted back inside it. Chevron COUNT is a glance,
           so a case pins it rather than the raw geometry. Since #1272 the count is the
           latched one, i.e. what a pilot actually sees over a second of hand-flying rather
           than what this one frame's angle would have said; a row that reports no mark has
           been inside the release band for as long as the card has been looking at it.
           A pilot reads a picture; a
           case reads a line, and this is the only bridge between them.
           Every one of them dashes when the mark was not drawn: no card, no heading for the
           rose half, no ground track for the crab dot, no glidescope bar -- either because the
           site authors no funnel or because its funnel stopped reaching this hull (#1341).
           bear=/place= are a new mark on the card (#1286). bear= is the bearing from the hull
           to the point dist= measures to -- the way to the strip -- and place= the lozenge the
           card drew at it on the rose. They answer a different question from hdg=, which is
           the heading a landing at the approached end is FLOWN, and that distinction is the
           ticket: on the Earth leg #1286 was filed from, the two sit 97 deg apart, and the card
           had a mark for only the second. A case that wants the way to fly reads bear=; one
           that wants the PICTURE reads place=. bear= dashes when the direction does not exist:
           the deck's reference point underfoot, where an azimuth out of the horizontal
           component would be jitter wearing a bearing's clothes (hsi::kBearFloorM). place=
           dashes for that too, AND for the reachable middle case where the figure exists but
           there is no rose to put it on -- a nose at the local vertical, which is what makes
           viewhdg= dash.
           funnel= says what kind of vertical answer the strip offers: "authored" (a RUNWAY with
           a 3 deg funnel this hull lies inside the reach of), "outofreach" (a funnel that exists
           and a tangent plane that stopped answering further back) or "none" (a site that
           authors no funnel). A row that refused the reading outright keeps the strip's own
           verdict -- why= is what says nothing was measured. The second token is #1341: point
           the card at a field hundreds of km away and every vertical figure on the row is the
           arithmetic of a plane tangent to the deck, which at 653 km stands 33.5 km ABOVE the
           ground it is over. So glide=, cdig=, glidy=, osgly= and osgn= all dash out there --
           the bar is struck on the card, and there is nothing off scale about it. above= and
           path= do NOT dash: they measure that plane, which stays exactly the plane it is; a
           case that wants the reach reads funnel= and hsi::kGlideCdiDeg rather than a figure
           here. Everything the row takes in the HULL's plane or the body's keeps answering at
           cross-country range: dist=, clos=, bear=, place=, trk=, and the strip's own hdg=/rwy=.
           eta=/eta_at= are the corner in the card's bottom right (#1347). eta= is the estimate
           in sim seconds -- dist/ clos, computed in hsi.h where tests/test_hsi.cpp can pin it,
           and dashed when the hull is not closing or is closing under hsi::kTrackFloorMps.
           eta_at= is what the corner ACTUALLY said, as a clock time ("07:21", "07:21+1" the
           day after), and it dashes in two cases that look the same on screen: no estimate, and
           an estimate more than a week of this world's clock ahead, where an hour attached to a
           day the corner cannot hold says less than "--" does. So eta= can carry a number while
           eta_at= dashes, which is also the state a card too small to fit both figures leaves
           the corner blank-ish. The card itself only goes up on a measured row, so both dash
           together with every other card figure on a refusal.
           t= is the sim instant the row was painted at, and it arrives with the ETA because
           that is a CLOCK answer: eta_at= is the time of day at t + eta, and a case cannot
           hold the corner to the calendar without knowing when the reading was taken. It is
           the same figure every other log line carries.
        */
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
        /* funnel= says which kind of vertical answer this strip offers: "authored" (a RUNWAY
           with a 3 deg funnel, and this hull inside its reach), "outofreach" (a funnel that
           exists and a tangent plane that stopped meaning anything further back -- #1341, edge
           at hsi::kGlideCdiDeg's one-full-scale line) and "none" (a site that authors no
           funnel). The words are hsi::funnelToken's, shared with the approach gates' [gatehud]
           row (#1345) so the two cannot say different things about the same strip. A row that
           refused the reading altogether never reaches the reach rule, so it keeps the strip's
           own verdict; why= is what says there is no reading. glide= follows the BAR rather
           than the flag: the metres-above-the-plane figure is a measurement that stays
           computed in the Read either way, and this prints only the rows where a bar actually
           went up -- the same gate as glidy=, so the figure and the pixel it came from cannot
           disagree about whether the axis was answered. */
        snprintf(funnels, sizeof funnels, "%s", hsi::funnelToken(h));
        /* end= says whether this row may claim an END of the strip at all (#1287):
           "chosen", or "abeam" -- within hsi::kEndChoiceDeg of the deck's abeam line, where
           picking a threshold is finer than the card's own hair. The runway number is 0
           there, and the two bars and the gate ladder refuse with it; dist, the place mark,
           closing and the ETA still answer. */
        if(h.why == hsi::Read::Measured) {
            snprintf(ends, sizeof ends, "%s", hsi::endToken(h));
        }
        if(drawn.glide) { snprintf(glides, sizeof glides, "%+.1f", h.glideErr); }
        if(drawn.card) {
            snprintf(ctors, sizeof ctors, "%.0f,%.0f", drawn.cx, drawn.cy);
            snprintf(rads, sizeof rads, "%.0f", drawn.rad);
            /* Both the pixel and the fraction follow the BAR, the way glide=/glidy=/cdig= do:
               when the axis is struck out there is no needle to have a position, and a figure
               for it would be the log claiming something the card refused to draw (#1287). */
            if(drawn.lat) {
                snprintf(latxs, sizeof latxs, "%+.0f", drawn.latX);
                snprintf(cdils, sizeof cdils, "%+.2f", needleLat);
            }
            if(drawn.glide) {
                snprintf(glidys, sizeof glidys, "%+.0f", drawn.glideY);
                snprintf(cdigs, sizeof cdigs, "%+.2f", needleGlide);
            }
            /* The off-scale chevrons' apex, from the same variable the outermost AddLine
               was handed (#1255) -- not its sign re-derived here. The pixel is the claim:
               a mark that slid back inside the box, or short of the box's own edge, is
               the bug this field exists to catch, and +-1 would report it either way. The
               count beside it is how many went up, so the mark's LENGTH is visible to a
               case rather than inferred from the pixel. */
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
        /* The card turns with g.hud.view, so it needs the same stale-snapshot guard the
           readout windows take (#790): a hull switched under this window would otherwise
           draw last frame's heading on top of this frame's strip. */
        syncShipView(g);
        drawHsiBlock(g, a, g.hsiSite());
    });
}

void drawUIDock(Game &g) {
    drawWin(g, W_Dock, [&] {
        Vehicle *a = g.ship;
        if(a == nullptr) { uiTextDisabled("(no hull selected)"); return; }
        /* One question, one answer: the strip is picked where every other target is
           picked -- the TARGET window's dropdown (#1243) -- and the window that reads
           it is the HSI (#1253). This panel used to switch itself over to the landing
           readout when the target stood on the ground; now it simply has nothing to
           plot, and says so with the dock verdict below rather than becoming a
           different instrument under the player's cursor. */
        /* One answer, from the same pass the dock gate runs (Vehicle::dockSituation),
           so what the dial draws is what the gate measured, not a second opinion. */
        const Vehicle::DockSit s = a->dockSituation();
        /* #1039: GO is the one verdict this panel cannot get by asking. A mate consumes
           the intent, and the gate acts before the window draws (#1040), so the only tick
           that ever answered Go is over by the time the panel looks; the honest answer
           from then on is NoArm. The game hands the fact over instead (Game::dockedJustNow)
           and it is shown only on the signature a mate leaves behind -- arm AND target
           gone. A pair the player has since re-armed keeps showing its own reason. */
        std::string matedWith;
        const bool justMated = s.why == Vehicle::DockSit::NoArm
                            && g.dockedJustNow(a, matedWith);
        constexpr double rad2deg = 180.0 / std::numbers::pi;
        /* The figures as THIS player's keys would fix them. The dial's contract is POSITIVE
           MEANS THE KEY BESIDE THE MARKER, and tick.cpp puts flip_yaw / flip_pitch between
           the key and the stick, so the inversion lands HERE -- not inside
           Vehicle::dockRead, which stays setting-free geometry. Ignoring it would tell an
           inverted pilot to press the one key that makes it worse. The translation flips,
           when they land, multiply the push and drift figures the same way. */
        Vehicle::DockRead d = s.read;
        if(g.flip_yaw) { d.turnYaw = -d.turnYaw; }
        if(g.flip_pitch) { d.turnPitch = -d.turnPitch; }
        /* The spin that matters here is the RELATIVE one: a pair where both hulls turn
           0.12 deg/s the same way is not a problem, while a pair where only one turns is
           un-dockable. Subtracting the two angular velocities is legal because
           dockSituation() refuses OtherFrame before it measures anything, so a measurable
           pair shares a frame -- and it is why this is NOT the flight panel's "Angular
           rate" row, which is spin relative to the hull's OWN frame and jumps when F6
           parks a hull and wakes it again (#1041). The dial must not report a twist nobody
           commanded. */
        const double twistDeg = s.b != nullptr
            ? glm::degrees(glm::length(a->hullAngVel() - s.b->hullAngVel())) : 0.0;
        /* The dial is the window. The gate meters and nudge figures the first pass built
           are gone: a pilot flies the ring, the x and the plus, and a column of numbers
           they have to translate into keys is a second instrument doing the same job
           slower. Text stays ONLY for the states that have no port-to-port line to plot --
           no arm, no target, a hull on the rails, a pair in different frames -- where an
           empty panel would read as a broken panel rather than as a refused dock (#1026's
           promise). */
        if(!s.read.measurable) {
            /* Named, because the active hull changes under the window (the ship list, a
               dock, a split) and a panel of bare words would otherwise be describing a
               hull nobody selected. */
            /* The arrow names the INTENT, so it keeps saying "(no target)" after a mate:
               a hull that no longer exists in the slot where a picked target goes reads as
               a target the pilot could still fly. The mate is said by name on the verdict
               line below, which is where the past tense belongs. */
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
                /* The rails are a warp switch, so name the switch. The number here is the
                   threshold the game tests (time_accel >= kRailsWarp, game.h) rather than a
                   rung on the decimal ladder, which steps 1, 10, 100: 10x flies, 100x does
                   not, and 11x is where the rule changes. */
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
        /* One live line at the 2 Hz instrument cadence: this panel is a gauge, so a
           per-frame print is a log nobody can read, and a printed line is the only way a
           test can EXPECT a number a pilot actually saw. Only while the window is open,
           which is a choice the player made. Units stay out of the line (as in [recwin])
           so a test comparing it to a drawn row has nothing to strip.
           at=/size= are the anchor pin: a window that loses its `.below` anchor silently
           centres itself, and the only sign is a panel sitting in the middle of the view.
           The width gate is not decoration: before a window's anchor resolves, the rect it
           reports is a placeholder, so a line printed that frame would pin a position
           nobody ever saw.
           Behind --dock-log (#1274), the same rule as --hsi-log: opening a window is the
           player choosing to look at it, not choosing to read a console at 2 Hz. In the
           refused states the panel says the same thing in words, so an always-on row is at
           worst a duplicate; in the MEASURED state the align/push/drift/twist/range figures
           exist only as dial deflections, which is exactly the case for asking. */
        if(g.args.dock_log
           && ImGui::GetTime() >= g.hud.dock_next_read
           && ImGui::GetWindowSize().x > 64.0f) {
            g.hud.dock_next_read = ImGui::GetTime() + kDockReadSec;
            const ImVec2 wp = ImGui::GetWindowPos();
            const ImVec2 wsz = ImGui::GetWindowSize();
            /* The line prints what the window SAYS, so a latched mate reads `why=go` with
               the absorbed hull in b= -- the same name the verdict line above the print
               named out loud, so a test EXPECTs what a pilot read rather than a log twin of
               it. b= is the OTHER HALF OF THIS VERDICT, as in [dock], not the picked target
               the arrow row shows; after a mate that other hull is gone. The latch can only
               ever reach the token-only branch below: dockSituation() answers NoArm before
               it builds a read, so `measurable` and `justMated` cannot both hold. */
            const char *whyTok = Vehicle::dockWhyToken(justMated ? Vehicle::DockSit::Go : s.why);
            const char *bTok = s.b ? s.b->displayName().c_str()
                                   : (justMated ? matedWith.c_str() : "");
            if(s.read.measurable) {
                /* turn= prints the FLIPPED figures, because that is what the dial drew and
                   what the pilot was told to press: a test that pinned the setting-free
                   numbers would pass on a screen nobody was looking at. push= and drift=
                   cannot be flipped -- tick.cpp applies flip_pitch/flip_yaw/flip_roll only
                   between the rotation keys and the stick, never to the RCS channels. */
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
   card must show in every scene and must not vanish on TAB, and the table's three gates
   -- scene membership, TAB hiding, default_open -- are each a way for a dialog to
   silently never draw. Called after the scene's UI pass and before drawToasts. */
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
    /* A frame about to be screenshotted draws no toasts: they land dead centre, so a burst
       of F12 presses photographs the previous shot's message. The queue is untouched, so an
       in-flight toast returns next frame. */
    if(g.screenshot_requested) { return; }
    const double now = SDL_GetTicks() * 0.001;
    /* The kToastVisible newest toasts that are still alive, NEWEST FIRST. Walking back
       from the end and stopping there needs no container at all: a fresh vector grown
       by push_back cost 2.6 allocations every frame a toast was up (#964). The
       n < kToastVisible test is the array's bound -- not the queue cap, which
       Game::toast keeps at kToastVisible * 2 for its own reasons. */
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

/* Force overlay (F4): arrows for the forces the last simulated substep
   applied to the active ship -- engine thrust, RCS pods, and the whole aero
   law (drag at the center of pressure, chutes at their canopy anchors, lift
   and control-surface forces at each surface, and the induced drag each of
   those surfaces pays at itself). Foreground draw list, like the VAB fuel-link
   lines: no depth test, always on top. Anchoring:
   the recorded pos is the application point rel COM AT RECORD TIME; the
   anchor is that plus the ship's CURRENT COM, so the ship's travel between
   the recorded substep and this paint pass cancels (see Vehicle::ForceVec).
   Arrow length scales with the camera-to-ship distance -- the strongest
   arrow spans a fixed fraction of it, so screen size stays legible at any
   zoom. A bottom-left legend names only the kinds on screen. */
static ImU32 forceKindColor(int kind) {
    switch(kind) {
        case Vehicle::kForceRcs:   return IM_COL32(80, 220, 255, 230);
        case Vehicle::kForceDrag:  return IM_COL32(110, 230, 110, 230);
        case Vehicle::kForceLift:  return IM_COL32(70, 210, 190, 230);
        case Vehicle::kForceChute: return IM_COL32(240, 230, 120, 230);
        case Vehicle::kForceCtrl:  return IM_COL32(200, 140, 255, 230);
        case Vehicle::kForceInduced: return IM_COL32(170, 150, 90, 230);
        /* Grey, deliberately not in the green/yellow drag family: this arrow is the
           plate's own shape bill (#455) and sits at the part, so it wants to read as
           a third thing rather than as a paler shade of the hull's drag. */
        case Vehicle::kForceSurfDrag: return IM_COL32(190, 190, 190, 230);
        case Vehicle::kForceThrust: return IM_COL32(255, 165, 40, 235);
        case Vehicle::kForceGround: return IM_COL32(180, 120, 60, 235);
        /* Steel blue: it is the hull's own force like kForceDrag, but it belongs to
           the hidden bodies and acts at theirs, so it should not read as a shade
           of the drag arrow (#947). */
        case Vehicle::kForceSide: return IM_COL32(110, 160, 230, 230);
        /* A paler twin of the lift arrow on purpose: same perpendicular-to-flow
           force, but it comes from the hull's own body rather than a wing, and
           sits at the part that earned it (#1097). */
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
            /* #485: a surface's arrow carries the angle of attack THAT SURFACE
               read, because that is the number its force came from. The SURFACE
               window's single AoA cannot say it: incidence, dihedral and any
               rotation under way split a ship's surfaces by degrees, and a twin
               pair straddles the rotation axis, so its two halves differ in SIGN
               mid-swing (#453, #483).
               #1058 routes the number through drag.h::formatAlphaDeg instead of a
               private "%+.1f". Its dash branch is NOT reachable for these two kinds
               today, and it is worth saying so rather than claiming a fixed bug: the
               lift loop records only past its `if(!pa.valid) continue` gate
               (vehicle.cpp:4399, then :4442 stamps the flag true), and a steering
               surface with no frame deflects to zero and is skipped before its record
               (drag.h::controlDeflection, vehicle.cpp:4608, then :4657).
               The flag is still carried rather than assumed, so a record site that
               ever learns to bill an unusable frame prints the same dash the log and
               the part window print instead of a leftover 0.0.
               The arrows a refused plate DOES draw -- its profile bill and its
               induced bill -- carry no angle fields at all, so they stay newtons
               only; that asymmetry has its own issue. The length assert covers this
               label the way wattCell covers its cell: the widest label the overlay
               can build is well inside 48 today, so it is a trip-wire, not a fix. */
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
        /* #1300: WHICH world the picture behind this menu is standing on. The title pick is a
           random non-star body (Game::pickTitleBody) and the hub frames the home body, so on a
           system with eighteen candidates a player can spend a session looking at a planet they
           have never seen and have no way to ask the name of. One gray line, under the version.
           Not a readout of the camera's live angle: the name of the BODY, which is what the
           backdrop is a picture OF. */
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
    /* "last" means the newest save by WRITE time, not the newest game dir
       (save.h:latestSave). This menu is Root -- open every frame -- so the saves/ scan
       refreshes at ~1 Hz. Cached as a path, never a pointer: the slot can be deleted
       between frames. */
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
        /* Deferred: the load tears the fleet down immediately, and this window
           is Root -- the rest of the frame's widgets would read the new world
           (or nothing) under a click that has not finished drawing (#304).
           `last` rescans at 1 Hz, so the slot is captured, not looked up again. */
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
    /* Recover Vessel ends the flight successfully. Shown whenever there is a
       ship to recover -- including a walking crew member, where recoverActive
       refuses. It used to hide for a walker while showing in other refuse-only
       states (in orbit, say); one rule, not two (#316). */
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
            /* The card answers inside drawQuestion, i.e. after this frame's
               refresh and paint -- so the teardown it starts waits for the top
               of the next frame, where a hook's would run (#304). */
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

// A save-slot name is a single directory under a game dir: whitelist to letters,
// digits, - _ . so it can never carry a path separator or be a dot-name. STRICTER
// than save.h's slugUsable on purpose (that is the floor every writer/reader of a
// name enforces, #269; this is the UI refusing a slot name with a space in it
// before the player has to type it again in the Load sheet's filter).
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
/* The hull-lift band, wider by design than the exhaust one: its low end IS the point
   (0 = wings-only, the switch R1's family opt-ins ship with), and 2x is where the hull
   stops being a hull and the CLI stays the door past that. */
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
        /* The hull's own normal force -- what a wingless hull flies on, and what every
           hull pays whether or not it has wings. Draft until Start like the row above.
           0x is not "off because it is broken": it is the wings-only world the game had
           before hull families opted into body_lift, and the reason an opt-in can be
           switched off without reverting the anchors that came with it. */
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
                /* Deferred (#304): startNewGame switches system and tears the
                   world down. nameBuf, systems and sysSel are all sheet-local
                   statics, so they would still EXIST when this runs -- they
                   would just hold whatever the next frame's draw left in them,
                   which is why the name and the scale are copied out. */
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

/* Re-derive this frame's row from a NAME (#78). Both columns of the Save/Load sheet are
   directory scans that run again under the open window, and list_saves() sorts, so a
   saved slot, a deleted one, or a saves/ touched elsewhere shifts every index below it.
   An index-selection therefore survives only by luck, and the luck is a Load or a Delete
   aimed at a save nobody picked. An EMPTY key means nothing has been picked yet, which
   defaults to the top row (the sheet has always opened that way, and quickload-by-Enter
   depends on it); a key that is not in the list THIS frame answers -1, which every button
   on the sheet already gates on, rather than quietly landing on the nearest neighbour. */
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
        /* Both selections are resolved from their key every frame, not carried as an
           index: the lists can be re-scanned underneath, and a re-scan re-sorts. This
           also makes an out-of-range index impossible, which is what the old clamp was
           papering over -- a clamp is how a wrong row gets loaded (#78). */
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
            /* The slot column is the long one -- 50 fixture saves with Game
               Debug on, a quicksave pool of up to 100 -- and imgui draws only
               what fits, so a save below the fold can be neither seen nor
               clicked. The filter narrows the column instead of scrolling it.
               `shown` holds INDICES INTO `slots`: the rows are a view, the
               selection is not, so Load/Delete still address the real slot
               list. The games column is not filtered -- it is short, and
               emptying it while its saves show would be confusing. */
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
               parking it on the first match would let Load fire on a save
               nobody picked (measured: select save_eva_yaw, type "padwall",
               click Load -> save_eva_padwall). The buttons gate on the
               selection being one of the rows on screen instead, and the
               frame-top resolve keeps it a real index into `slots`. */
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
                   the fleet immediately, and this sheet is drawn last in every
                   scene only by convention. loadFrom does the load, the scene
                   decision and the failure toast, and adopts the game's
                   identity so the next save lands here. */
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
            /* Only the player's own saves/ is deletable. The fixture rows come
               from a root the sheet can list but never write (game.h
               extra_save_roots), and they are git-tracked files other cases
               load -- one stray click would destroy a fixture nobody can put
               back by playing. */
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
   events.cpp) and it says what that part IS -- identity, mass, size, thrust,
   what it holds -- and, if it is a capsule, one dropdown per seat listing the
   kerbals standing on the pad. Choosing a seat is what makes a launch fill NAMED
   seats instead of drawing people off the pad FIFO (VabState::seatAssigns,
   game.h). The read-only half is the VAB twin of flight's part windows
   (drawPartWindows). It is read-only because the build tree carries no resource
   state (BuildPart, shipdef.h:346) and Vehicle::init fills every tank to capacity
   when the ship is built (vehicle.cpp:1285): these are the numbers the ship
   launches with. Editing fill would be a feature of its own -- it has to say what
   a fuel GROUP's fill means before one part's fill means anything.

   Plain Begin/End, placed once per open with ImGuiCond_Appearing -- unlike the
   flight part windows, which now measure their size and re-place every frame
   (drawPartWindows). There is only one at a time (partWinId, game.h:245) and
   opening it resets partWinPlaced, so it follows the click and cannot overlap
   another part's window; #324's "stacks on itself" premise is wrong and says so
   there. A user-placed popup, not a slot window.

   The seat dropdowns go through uiBeginCombo, so --ui-list and --ui-click can
   name them (#251 is closed), and --ui-focus aims the right-click at a named part
   (#311 is closed), so the whole window is driven by clicks in the suite. The
   double-seat plan the window refuses to build is pinned by seatPlanProblem
   (tests/test_hooks.cpp), which is the same guard the launch runs. */
void drawVabPartWindow(Game &g) {
    if(g.vab.partWinId.empty()) { return; }
    /* Not const: the placement buttons below (#1047) write this part. Holding a
       pointer into g.vab.build.parts is safe HERE for one reason -- this lookup
       runs every frame after the ops that swap that vector. Detach subtree and
       Delete##sel live in the "VAB" panel above, whose End() precedes this
       function, and vabPlace (the only appender) runs after the whole UI pass
       (main.cpp's vabClickAfterUI). So a part deleted this frame is caught by the
       nullptr test below rather than being read through a stale pointer -- and
       anything added here that mutates the vector from inside this window would
       dangle, which is why the dossier re-derives from partWinId instead of
       caching an index. */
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
        /* Near the click, flipping sides when there is no room (as
           drawPartWindows). The size below is an ESTIMATE, not a measurement --
           imgui has not auto-fitted this window yet -- and it is a loose one: the
           widest card measured is 625px (a jet's Jet: row is ~84 characters), so
           the flip fires late for that part and early for a 284px capsule. It is
           only the first guess; the clamp after Begin is what keeps the card on
           screen, using the size imgui actually measured. */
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
        /* Keep the card inside the work area, every frame. The placement above
           cannot know the width: the window auto-fits to its widest Text row, and
           a Jet: row is ~625px, which at a 1000px-wide viewport put the card 137px
           off the right edge. imgui's auto-fit clamp bounds the SIZE, not the
           position, so nothing else rescues this. A row outside the viewport is
           not just clipped -- --ui-click never registers an item that fails its
           clip test, so it stops existing for the suite. GetWindowSize is last
           frame's, which is final two frames after the window appears. */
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
           hold at launch, because Vehicle::init tops every one up when it builds
           the ship. That is capacity, not what an engine would burn: a part
           carrying something the game counts as inert load shows up here too.
           partLoadMass is that sum -- the same one the loaders price, so this
           window cannot drift from what the ship actually weighs at the pad. */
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
                /* The shade dot needs a gutter of its own. A combo popup sizes
                   itself to its WIDEST row, so a dot pinned to the row's right
                   edge lands on that row's last glyph -- and a dot in front of
                   the name would have to rename the row, which is what
                   --ui-click addresses ("##Combo_00/Bram", #326). Widening the
                   rows' left padding moves the text, not the label. */
                const float dotr = ImGui::GetFontSize() * 0.28f;
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,
                                    ImVec2(dotr * 2.6f,
                                           ImGui::GetStyle().FramePadding.y));
                if(ImGui::Selectable("Empty", cur == 0)) {
                    vabAssignSeat(g, bp->id, slot, 0);
                }
                if(pad != nullptr) {
                    for(const Part *suit : pad->crew) {
                        /* Every suit standing on the pad wears a roster entry
                           (crew.h: the roster is the cast), so its id is always
                           a legal key for the plan. id 0 belongs to the "Empty"
                           row above -- a plan marker, not a person (#394). */
                        assert(suit->kerbal != nullptr && suit->kerbal->id != 0);
                        const KerbalProfile &kp = *suit->kerbal;
                        /* Already in another seat of THIS build: naming one
                           person twice makes the launch refuse, so grey it out
                           instead of offering the refusal. */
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
                        /* Drawn after Selectable, whose rect it needs: the dot
                           sits in the left gutter the FramePadding push bought,
                           clear of the name at both ends of the popup. */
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
        /* #1047: placement. The edge decides where a part MATES; these move it from
           there. "gap" is the authored "offset" -- a gap along the attach axis or
           the contact normal, until now only settable by hand in a ship JSON -- and
           the shift is metres in the PARENT's frame (see ShipPart::shift: its Z is
           the parent's stack axis, not the contact normal), which is why the row
           says IN WHICH PART that frame belongs to. Both land in the SOLVED pose
           rather than beside it, so a part added to a moved part hangs off where
           the moved part went; "on the ship" is what the solve made of the request,
           and a child's row moves by the same amount as its parent's. 0.05 m a
           click, 0.5 m with Shift held across the click. Nothing checks for
           overlap: a part floated off its neighbours is the builder's call, and it
           welds where it was left. The gap clamps at 0 because the loader refuses a
           negative "offset" -- a button that went negative would save a file the
           game cannot load. Both rows print AFTER the buttons, so on the frame a
           click lands they describe the same pose rather than one step apart, and
           both go through uiText (#601) so --ui-list sees the numbers. The root has
           no edge to move along, and says so: the ship frame is built on it. */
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
            /* #1151: WHICH of this part's stack ends mates the parent's node. A
               docking port onto a docking port wants the far end -- nose to nose,
               which Vehicle::noteAuthoredDockSeams turns into a DockSeam at build,
               so the pair can be pulled apart in flight. A surface edge bolts to a
               facet and has no ends to choose between, so the button is registered
               but greyed (#601: the reason has to be visible to --ui-list) rather
               than offering a control that does nothing. */
            if(bp->attach == AttachMode::Surface) {
                ImGui::BeginDisabled();
                ImGui::Button("flip##pos");
                ImGui::EndDisabled();
            } else if(ImGui::Button("flip##pos")) {
                vabFlipPart(g, bpIndex);
            }
            ImGui::SameLine();
            if(ImGui::Button("reset##pos")) {
                /* Back to what the DESIGN said, not to zero: "gap" is an authored
                   field, and the editor has no undo, so a reset that flattened it
                   would quietly re-gap a joint a player saved by hand. The baseline
                   rides on the BuildPart, so it survives re-picking the part -- a
                   baseline kept on the card would be thrown away by the very action
                   that opens the card. */
                if(bp->offset != bp->authoredOffset || bp->shift != bp->authoredShift) {
                    bp->offset = bp->authoredOffset;
                    bp->shift = bp->authoredShift;
                    moved = true;
                }
            }
            if(moved) {
                g.vab.build.recomputePoses();
                /* fflush like every other [vab] line: under the harness stdout is a
                   block-buffered pipe, and a case that ties this to a --ui-list dump
                   needs the two in the order they happened. The parent's ID goes in
                   because these are the parent's axes -- the same reason the row
                   names it -- and "gap" prints unsigned to match the row, since a
                   sign on one channel and not the other is #334's two-spellings bug
                   waiting to happen. */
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
            /* The edge itself, in the ids the ship file will carry. top<->bottom is
               one long adapter; top<->top turns this part end over end so the two
               free ends face each other (#1151). After the buttons, like the rows
               above, so a click's row describes the pose the click just solved. */
            if(bp->attach != AttachMode::Surface) {
                uiText("edge: %s on %s <-> %s on this part",
                       bp->parentNode.c_str(), par.id.c_str(), bp->childNode.c_str());
            } else {
                uiTextDisabled("edge: surface -- no stack ends to choose");
            }
            /* #1151: what the half that LEAVES this seam is called. A ship file has
               always been able to say it ("undock_as", read by
               Vehicle::noteAuthoredDockSeams); the editor had no way to, so a pair
               flipped here left as "<def> <part id>" and the undock toast read like a
               name collision. Only a port stacked on a port can become a seam, so the
               field appears there rather than on every part, where it could never mean
               anything. */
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
            /* Registered like the two rows the root does not have: "why is there
               no placement block here" is a fact the player reads, and a plain
               imgui row would make it the one thing in this block a case cannot
               see (#601). */
            ImGui::Separator();
            uiTextDisabled("placement: root -- the ship frame is built on it");
        }
    }
    ImGui::End();
    if(!open) { g.vab.partWinId.clear(); }
}

/* One place invalidates the Staging window's cache (#293). The rows and the
   id -> index map the fuel-link overlay needs share one signature key, so they can
   only disagree with each other if one is forgotten here. Two readers: the window
   body, and the overlay -- which draws whether or not the window is open. A build
   with no fuel links and the window closed still pays nothing, because neither
   reader asks. The signature is passed in rather than computed here: it is O(parts)
   and both readers run in the same frame, so the caller memoises it once. */
static void ensureStagingCache(Game &g, uint64_t sig, double gLaunch) {
    if(g.vab.stagingSig == sig) { return; }
    g.vab.stagingSig = sig;
    g.vab.stagingRows = computeStaging(g.vab.build, gLaunch, g.args.exhaust_scale);
    /* The grouping the ladder draws, on the same key: rows and groups describe the same
       build or neither does. (#1022 dropped the third thing that used to sit on this key,
       validateStaging's verdicts, with the window that printed them -- the checker still
       runs where it is read: --stage-dump above, --fleet-report in main.cpp.) */
    g.vab.stagingGroups = stagingLabels(g.vab.build);
    g.vab.partIndex.clear();
    for(size_t i = 0; i < g.vab.build.parts.size(); i++) {
        // Last match wins, which is what the overlay's whole-vector scan did. Part ids
        // are unique (nextBuildId, and graftTree uniquifies on collision), so this is
        // form rather than behaviour.
        g.vab.partIndex[g.vab.build.parts[i].id] = (int)i;
    }
}

void drawVabUI(Game &g) {
    /* A ladder row sets the hover tint; nothing in the ladder runs to clear it once the
       window is gone -- hidden by TAB or closed by its own X -- so clear it here, above
       every gate, rather than strand a tint on an index of a build that may change under
       it. The ladder body clears it again as it draws (rows set it as the mouse passes). */
    if(!g.ui_visible || !winOpen(W_Staging)) { g.vab.listHover = -1; }
    /* TAB. The top bar is a registered window and drawWin already suppresses it, but the
       two panels below are raw ImGui::Begin calls -- not in the window table -- so this is
       their only gate. */
    if(!g.ui_visible) { return; }

    int hoveredLink = -1;   // the fuel-link list row under the mouse (overlay reads it)

    /* Free-port gizmos: a green dot at every unconsumed stack node, projected to window
       pixels (projectPixel). Drawn on the foreground layer so the far-side ports stay
       discoverable. */
    if(g.camera != nullptr) {
        ImDrawList *dl = ImGui::GetForegroundDrawList();
        /* One pass over parts covers every port this loop asks about. Asking port
           by port was parts x nodes x parts -- every question walked the whole
           build comparing id strings: 69.9 us/frame at 268 parts, 232 us at 500,
           which made it the largest per-frame cost in the VAB (#542). */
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

    // g.vab.saveName holds a NAME, not a path -- .json and where the file lives
    // are vabSave's business. vabEnter seeds it; load and clear update it.
    // The load picker: vehicle NAMES from the stock tree, the player's data-dir
    // ships/ and -- when Game Debug's dev-vehicles switch is on -- the defs
    // marked "testship": true plus the dev tree kFixtureVehicleRoot. The roster
    // is a set of names, so which tree a row opens is shipDefFile's call (vab.cpp:
    // dev tree first), not this listing's order. Cached, re-read on mtime change
    // or a flip.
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
                // HeightLarge: the default popup is 8 rows and Kerbin's site list
                // now holds twelve -- eleven pads plus the space dock, which is
                // flagged VAB_LAUNCH_PAD (#1275 added five airstrips and three
                // pads) -- so the picker stopped drawing the last two. e2e
                // vab/1133-a counts the popup's rows to keep that honest.
                if(uiBeginCombo("##vabsite", siteLabel.c_str(),
                                ImGuiComboFlags_HeightLarge)) {
                    if(hb != nullptr) {
                        for(auto *p : hb->pads) {
                            if(!p->hasFlag("VAB_LAUNCH_PAD")) { continue; }
                            // Unique id: two pads may share a display name.
                            ImGui::PushID(p->id.c_str());
                            /* [runway] / [pad] (#1282): this is the picker where the tag
                               pays -- the flag decides the spawn pose, and the name alone
                               does not say so. g.vab.siteName keeps matching p->id. */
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
    /* #499: the stability of THIS ASSEMBLY, asked before it has ever met the air.
       Same law the flight lift loop bills (drag.h::LiftSlopeSum), at the one flow a
       build can be asked about without instruments: straight ahead, at each mount's
       own incidence. It is the number the drag log prints in flight (CLa / SM=),
       computed here off the parts on the pad rather than off a sim run, so a tail
       mounted ahead of the wings fails at the bench instead of on the runway.
       Crewed as the launch will be: each seat costs one suit from the pad's pool,
       because a 97 kg kerbal in the nose is 0.18 m of the margin (that is what
       turns the skiff's +0.37 m into the +0.55 m it flies with). No crew standing,
       no occupant mass. What it cannot see is the stall droop or a rotation: a ship
       that reads +0.6 here can still stop resisting mid-tumble, and only the flight
       number (the SURFACE window) shows that. */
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
            /* Same +-0.005 verdict as the flight window's SM row (#1106 review):
               %+.2f prints +0.00 either way, and one law must not call the same
               margin "restoring" on the pad and "(neutral)" in the air. Through
               uiText (#601): a placement shift moves the part this margin is
               measured from, so the suite has to be able to read the number. */
            uiText("Aero: CLa %.1f m2/rad  SM %+.2fm %s",
                        stab.slope, stab.margin,
                        stab.margin > 0.005
                            ? "restoring"
                            : (stab.margin < -0.005 ? "diverging" : "neutral"));
        } else {
            /* Dashed, not zeroed: LiftSlopeSum::usable refuses to quote where the
               average of a cancelled sum landed (#454's Np=+15.9 m lie). The reason
               stays off the row -- an instrument reads "-", the manual says why.
               Registered like the row above so the pair has one channel: which half
               of the pair printed is the fact a case can then pin. */
            uiTextDisabled("Aero: CLa %.1f m2/rad  SM -", stab.slope);
        }
        /* #1108 (was #1106's bridge row): hull lift is no longer counted and left
           unpriced. The pad runs the flight pass's own silhouette chain on the
           solved poses, so this pair and the flight pair answer with one law. The
           row stays because the split is the fact a builder cannot guess: a hull
           that is entirely behind another shows the air nothing, so two opted-in
           hulls can price as ONE -- res/ships/two_hulls.json does exactly that, the
           2 m hull touching aft at 1.65 m inside the 4 m hull's shadow, and its
           whole effect on the margin is its 21.78 kg of mass. Saying "1 of 2" is
           what stops that reading as a bug in the number above it.
           The pad still poses alpha 0 with no rotation and no wind, and it projects
           the parts on the pad rather than the parts in flight: a seated suit is a
           Part to #945 and is not one here, and a stowed leg is hidden in flight
           but projected here. */
        if(stab.hullParts > 0) {
            uiText("Aero: hulls %d of %d lift, CLa %.1f",
                   stab.hullSeen, stab.hullParts, stab.hullSlope);
        }
    }
    /* #644: the electrical counterpart of the Aero row above -- the terms the flight
       balance prints, asked of the parts on the pad with no sim running. buildPower() sums
       PartDef's own accessors, the same ones powerTick() sums over a live hull (#575), so a
       term is never stated two ways. The pad is not the flown hull: staging drops parts,
       wheels_enabled can switch the drums off, and what they bill is what they deliver
       (#648). What THIS screen can answer is the build question -- can the hull pay for
       what it carries, and can it ever work its drums.
       Rows stay near the Aero row's length: the VAB window opens 340px wide and imgui
       clips rather than wraps, so a long row is cut off mid-value.
       The presence test is the test powerTick runs (Vehicle::ecSystemPresent): a hull with
       no generator, no constant draw and no store has no EC system, so the sim leaves it
       ungated and this screen must not invent a drum bill it will never charge. */
    {
        const BuildPower pw = buildPower(g.vab.build);
        if(Vehicle::ecSystemPresent(pw.genW, pw.constW, pw.storeWh)) {
            /* Whole watts: this is a build-time estimate, and quoting the debug block's
               decimals would only invite reading the two printings as one. */
            uiText("EC: gen %.0f W  const %.0f W  store %.0f Wh",
                   pw.genW, pw.constW, pw.storeWh);
            /* Rated, and saying so: #642's gate weighs the rating, while the bill is
               whatever the drums deliver, which no build screen can know. */
            uiText("EC: wheels %.0f W rated", pw.wheelRatingW);
            /* The verdicts, only when they are bad. The first is the at-rest balance --
               gen minus const, since a hull that commands nothing bills no drums (#647).
               Such a hull lives on its store, and #652 is what happens when it empties
               mid-warp with nobody watching. Guarded at 1 W because the row prints whole
               watts: a sub-watt drain would read "drains 0 W", which looks like no drain. */
            if(const double burn = pw.constW - pw.genW; burn >= 1.0) {
                uiText("EC: at rest drains %.0f W, %.0f h aboard", burn, pw.storeWh / burn);
            }
            /* The second is powerTick's own gate -- gen must cover const plus the drums'
               rated demand -- asked at the worst the drums can ever ask. Over that line a
               hull still steers, on its store, until the brown-out latch closes it (#642,
               #654), so the row names which of the two pays rather than calling the build
               impossible. With no store aboard there is nothing to run them on. */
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
                /* Clamped at both ends, not just the floor: the box takes any integer
                   a player types, and a label outside the ship's own sequence becomes
                   the top of its staging order -- the counter starts at the highest
                   stage any part carries (vehicle.cpp:1650-1658). #517 removed the cost
                   reason for this ceiling, not the reason. */
                st = std::clamp(st, 1, kMaxStage);
                if(st != bp.stage) {
                    /* Recorded before it is written, by ID rather than `sel`: the ops under
                       this box swap the parts vector, and so does whatever the player does
                       next frame, so an index is not a name (#1013). `typed` is what makes a
                       held arrow one undo rather than one per repeat frame. */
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
    /* No fallback gravity. The loader refuses a system whose home body is missing
       (system.cpp), so a null launch body is a bug in this file rather than a world
       to print a made-up 9.81 for -- the same silent default #708 deleted from the
       data files, and a TWR computed against it would read as a verdict. */
    assert(lbody != nullptr);
    const double gLaunch = lbody != nullptr ? lbody->g : 0.0;
    /* One signature per frame, whichever reader asks first. It costs 2.5 / 5.1 /
       11.4 / 21.3 us at 59 / 120 / 268 / 500 parts, which is the same scale as the
       per-frame lookups it guards: computing it at both readers made the default
       case (Staging window open, links present) slower than the scan it replaced.

       Memoising is only sound while nothing between the two readers edits the build, and the
       Staging window DOES edit it. The two whole-stack buttons (Auto-stage, Undo staging) sit
       above this window's cache call, so they write before it takes the key. The ladder's step
       buttons cannot: the ladder draws from the cache, so it must read first and write after,
       which is why the ladder sets `ladderEdited` and the frame drops the memo below it (#1022
       review). The Delta-v table and the fuel-link overlay sit below both, so every reader
       still describes the same build. Anything that mutates the build after this window without
       going through one of those four handlers breaks that -- and the assert at the overlay
       cannot see a label edit, which leaves the part count and the id map alone. */
    uint64_t frameSig = 0;
    bool frameSigDone = false;
    auto frameSigOnce = [&]() {
        if(!frameSigDone) {
            frameSigDone = true;
            frameSig = stagingSignature(g.vab.build, gLaunch, g.args.exhaust_scale);
        }
        return frameSig;
    };
    /* The ladder (#1022): one rung per label the build carries, and under each rung the
       parts that DO something at that press. It reads bottom-up the way the rocket stands:
       the floor label at the top of the window, the FIRST press at the bottom rung.

       Drawn BEFORE the Delta-v table because draw order is call order (uiwins.h:21) and the
       frame's staging signature is memoised: this window writes to the build, so it takes the
       key first and hands on what its own step buttons changed. */
    bool ladderEdited = false;
    drawWin(g, W_Staging, [&] {
        /* Rows set this as the mouse passes them; clearing it at the top of the body is what
           stops a tint outliving the row it came from. */
        g.vab.listHover = -1;
        if(g.vab.build.parts.empty()) {
            ImGui::TextDisabled("empty build -- place a part");
            return;
        }
        /* The two buttons that number the whole stack at once (#1012) or take the last
           staging edit back (#1013). They live here rather than next to the part's number
           box because they answer a different question: that box is one part, this is the
           whole stack, and the undo covers whichever of the two moved the label. */
        if(ImGui::Button("Auto-stage")) {
            StagingPlan plan = autoStage(g.vab.build, g.vab.fuelStaging, g.vab.stageFromScratch);
            /* A plan's note is about the SHAPE of the stack -- which part, which label, what
               the tree cannot see -- and it runs past 160 characters, which in the toast font
               is about twice the width of the screen (#1027): the player gets the middle of a
               sentence and nothing to do about it. So the banner says only what happened and
               the note goes to the log, where --fleet-report prints the same text. The tag is
               [autostage], not [toast]: Game::toast's mirror is what the e2e `toast` list
               reads as "what the player saw", so logging under [toast] would put the note back
               on screen for the tests to bless. */
            auto logNotes = [&plan] {
                for(const std::string &n : plan.notes) { printf("[autostage] %s\n", n.c_str()); }
                fflush(stdout);
            };
            if(!plan.applied) {
                /* The build is untouched. A plan that cannot be worked out is not recorded, so
                   Undo still points at the player's own last edit. Two verdicts rather than
                   one: a ship with no decoupler is not broken, it is a single stage, and "can't"
                   on it reads as a broken feature -- that is the commonest refusal by a wide
                   margin (28 of 35 shipped hulls, --fleet-report). */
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
                /* The plan IS the undo record: changes() already names part, id, from, to.
                   Not `typed`, so it never merges with the hand edit above it -- a plan that
                   happens to move one part is still a plan, and one Ctrl+Z must not take
                   back the player's own retype as well. */
                const int moved = (int)plan.changes.size();
                recordStagingEdit(g.vab.stagingUndo, std::move(plan.changes), false);
                g.toast("Auto-staged %d part%s from the stack -- Ctrl+Z to take it back",
                        moved, moved == 1 ? "" : "s");
                logNotes();
            }
        }
        ImGui::SameLine();
        /* The stack is read BEFORE the click: taking the last edit back empties it, and
           EndDisabled() would then never run -- imgui asserts on that (the first run of
           this button crashed the editor). */
        const bool canUndo = !g.vab.stagingUndo.empty();
        if(!canUndo) { ImGui::BeginDisabled(); }
        if(ImGui::Button("Undo staging")) { vabUndoStaging(g); }
        if(!canUndo) { ImGui::EndDisabled(); }
        ImGui::SameLine();
        /* The chord this button answers to, read out of the key map instead of spelled out:
           the slot is rebindable, so a hardcoded "Ctrl+Z" starts lying the moment the player
           rebinds it. Same as the flight readout's "Brakes: on (Space)". */
        {
            const auto &bb = g.binds.perSlot[(size_t)Slot::UndoStaging];
            ImGui::TextDisabled("%s", bb.empty() ? "(unbound)" : bindLabel(bb[0]).c_str());
        }
        /* Two switches under the buttons (#1035, #1031): what Auto-stage should read the press
           order from, and whether to read the ship's own numbers at all. Both always drawn rather
           than shown when they apply: a control that appears and disappears is one the player
           cannot find or remember. Neither edits a part, so unlike the two buttons above they never
           touch the frame's staging signature. */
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
           partIndex memo (#527). Count them BEFORE the loop that dereferences them: an assert
           placed after the loop is a post-mortem, not a guard. Every group entry names a part
           and every part sits in exactly one group. */
        size_t grouped = 0;
        for(const StagingLabel &L : grp) { grouped += L.parts.size(); }
        assert(grouped == g.vab.build.parts.size());
        if(ImGui::BeginTable("staging_ladder", 3,
                             ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg
                             | ImGuiTableFlags_SizingStretchProp)) {
            /* One column of names and two of step buttons: the window is the rocket, not a
               spreadsheet, and what tells a part from its neighbour is hovering the row (the
               part tints on the ship, gameui -> render.cpp).

               No scroll bar, deliberately: a scrollable table registers its rows under
               staging_ladder_<hash> ids, and a --ui-click path built on a hash is a test that
               breaks whenever this table changes shape. A very large hull buys a very tall
               window instead; if that ever hurts, the fix is a stable row id, not scroll. */
            ImGui::TableSetupColumn("Stage", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26.0f);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26.0f);
            /* Ascending, so the first press lands on the bottom rung -- the inverse of the
               order this window used to have, and the same thing the rocket looks like
               (#1022). */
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
                    /* Only the parts that answer at a press. A label on anything else fires
                       nothing, so its row was noise; it is NOT inert at the ladder's ends,
                       which is #1023's problem rather than this table's. */
                    if(stageRoles(bp.def) == 0u) { continue; }
                    bool rowHover = false;
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    /* The display label, not the machine name and not the id: the part card
                       and the selected-part line both read "Capsule (2m)". The id rides the
                       REGISTRY only (uiTextId, #1022) -- two rows of the same def would
                       otherwise register identically, which is what #165 removed from the
                       Controls list, and the Palette already does this ("Capsule (2m)##capsule"). */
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
                    /* The whole row, not just the name: the buttons are the part of the row a
                       hand is actually over, and a tint that drops out there reads as "this
                       engine is not that engine". */
                    if(ImGui::IsItemHovered()) { rowHover = true; }
                    if(rowHover) { g.vab.listHover = idx; }
                }
            }
            ImGui::EndTable();
        }
    });
    /* A step button writes AFTER this window takes the frame's key -- the ladder has to read
       the rows before it can put a button next to one -- so hand the change on instead of
       letting the Delta-v table and the fuel-link overlay reuse a pre-click signature. The
       ladder itself still shows the rung the part left until next frame: its rows are this
       frame's cache, and a one-frame lag on the row that moved is cheaper than rebuilding the
       groups twice per click. */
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
        /* Recompute only when the build changed (#293): this redraws every
           frame, and the burn simulation is the most expensive thing in the
           editor. The signature hashes exactly what computeStaging reads --
           part ids, defs, parents, stages, fuel-link endpoints, launch g,
           exhaust scale -- so a place, delete, detach, re-parent, a stage
           number or a link misses the cache and refreshes the rows on the
           spot, while an edit that cannot move a number (a rotate, which only
           touches angle and roll) correctly does not. */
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
            /* Bottom-up. rows[] is FLIGHT order -- rows[0] is the first press -- so drawing
               it back-to-front puts the boosters at the bottom of the window, the way the
               rocket stands on the pad (#1022). Nothing about a row itself changes. */
            for(size_t i = rows.size(); i-- > 0;) {
                const StageRow &r = rows[i];
                totalDv += r.deltaV;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                /* The label cell registers, the numbers do not: what a test needs to pin is
                   which order the presses come out in, and a stage number is the one cell here
                   that is unique per row. Plain ImGui::Text rows are invisible to --ui-list
                   (uiinput.cpp), which is what made the inversion unpinnable when it landed. */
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
            /* The order verdicts (#1010) and the by-label view (#1011) used to print under
               this table. The view is the Staging window now (#1022); the verdicts stay in
               validateStaging and still reach the log through --stage-dump and
               --fleet-report, which is where a numbering gets fixed. */
        }
    });

    /* Fuel-link overlay lines (drawn last, foreground layer: always on top, no depth
       test). Flow reads from a dimmed source half, a bright destination half, an arrowhead. */
    if(g.camera != nullptr && !g.vab.build.fuelLinks.empty()) {
        /* Cached lookups, not a scan per link (#527): resolving both ends of every
           link against every part cost 11.8 us per frame at 268 parts and 24 links,
           50.6 us at 500 parts and 45 -- and both arms resolve every link to the
           same pair of parts, which is what makes the comparison mean anything. */
        ensureStagingCache(g, frameSigOnce(), gLaunch);
        /* The frame's signature is memoised, which is only sound while nothing between
           the two readers edits the build. The staging window body above DOES edit it (the
           Auto-stage and Undo buttons write before that body takes the key; the ladder's
           step buttons write after it and clear the memo on the way out). This reader sits
           below both, so it cannot see a build the ladder did not. Anything that mutates
           the build below the staging window without clearing the memo breaks that. This is
           the tripwire: a stale key would leave indices past the end of `parts`. */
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
    /* Walked by index because a row's "x" erases from the live list. The loop
       stops the moment a row really goes away (see `removed` below), so no index
       is reused after the erase. */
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
    /* fitMapView below pairs a body with the conic in g.hud.view, and that snapshot
       carries the stamp of the hull the STATE pass saw. Nothing trips it today: this
       window draws first in trackingDrawUi, and a row click lands in the sync atop
       drawUIReadouts or in next frame's refresh. The call is here so that order stops
       being load-bearing -- re-take the snapshot before pairing it (#810; drawUIMap
       has carried one since #235). */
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
    // Zero padding + border and an opaque BLACK canvas: the Tracking map is its own
    // backdrop and meets the loop's black Sky clear, so the auto-fit window's shortfall
    // shows no seam. Pushed before drawWin so contrastingColor(WindowBg) picks light ink.
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, 1.0f));
    drawWin(g, W_TrackingMap, mapOpts, [&] {
        // The focus body: the ship's parent when there is one, else home (a new game before
        // its first launch). Ship-specific bits are absent then.
        TerrainBody *focus = ship ? ship->m_parent : g.home;
        // Same fit as the flight map: the orbit's reach around the body, not a
        // fixed zoom. With no ship, g.hud.view describes a dead vessel, so the
        // fit falls back to the body's own disk.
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

        // Clipped to the viewport and labels deferred to the end, exactly as in the
        // flight map. This window IS the viewport, so the clip matches what imgui
        // already clips a window to -- it is here so the two map windows behave the
        // same way, and so a future control row inside this one cannot be painted over.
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

            // Every ship in the system -- any SOI: a Kepler conic around its OWN central body,
            // projected into the focus's frame. An escaping ship has no closed orbit -- sample()
            // returns empty -- so only its marker shows.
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
// The system as a tree, one row per body: name (indented by depth), research VALUE
// tier, APPROACH dv, % DISCOVERED. Selecting a body adds its DOSSIER. Under a body
// hang its stations (#886), one row each, which carry a dossier of their own -- where
// the thing is, so the atlas answers "what is out there to fly to". --atlas-dump
// prints the same rows.
// Rows are PRE-BUILT, not computed per frame (the Lab's #87 pattern): buildAtlasRows
// fills g.atlasRows on scene entry, both self-heal on g.science.version.
namespace {
/* Indent per tree depth in the atlas list (spaces). Three reads as a tree but costs a
   character per level, and the list column is only 30% of the window: catalogue comets
   ("67P/Churyumov-Gerasimenko") and station display names ("Kerbin space dock") are the
   long rows, and imgui clips a Selectable's text with no ellipsis -- the name just stops.
   Named so it is one knob to turn if the rows still do not fit. */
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

/* The air's mix as SHARES (0..1), biggest gas first (#552 A4b, #630). The dossier
   prints one row per gas: the whole mix used to be one string, and a four-gas world
   overran the dossier column, so the row ended in a "+2 more" tail that read like a
   data error (2026_11_05 UI pass). A body that authored no mix shows the dry-air
   default it actually flies, which is what the loader resolved its molar mass and
   gamma from.
   Normalizing here rather than at the print keeps the rule in one place: divide by the
   mix's own total, exactly the grouping atmo.h:resolveMix uses, so the printed shares
   sum to 100 whether or not the authored fractions do. stable_sort because the dossier
   claims the ORDER is information, and two gases at the same fraction should stay in
   the order the file authored them rather than shuffle between builds. The loader
   rejects an unknown gas, a negative or NaN fraction, and a mix that resolves to
   nothing (system.cpp), so the asserts state what it guarantees rather than
   negotiating with a state that cannot arrive. */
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
/* [written chars] snprintf for the dossier's rows, with the one thing snprintf does not do:
   say how much it WANTED. A dossier row is a fact an e2e case pins by regex, and a truncation
   loses words in the middle of a sentence the player reads -- a provenance marker or a named
   dash would go missing while every number beside it stayed right. assert() is live in this
   build (no -DNDEBUG), so a row that outgrows its buffer is a crash in front of the test
   rather than a quieter file. */
static int fmtRow(char *buf, size_t n, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    const int want = std::vsnprintf(buf, n, fmt, ap);
    va_end(ap);
    assert(want >= 0 && want < static_cast<int>(n));
    return want;
}


void atlasDossier(const TerrainBody &b, std::vector<AtlasFact> &f) {
    /* v carries the longest row in the dossier, and fmtRow below ASSERTS rather than
       truncating -- losing a fact a test pins is the worst failure this function can have, and
       a silent snprintf truncation is how it would look. The longest value today is the #830
       `ground lag` row (89 chars at Pol: `0.4795 rad of phase (hottest ground up to 25.6 deg /
       17.98 h past noon; day 10d 12:42:22)`), and both its angle and its day grow with what a
       hand-authored file can ask for (a tau near kLagTauMaxPhase and a slow rotator), as does
       the #801 provenance marker on `ground anchor` -- a file's `temperature_src` is free text,
       bounded only where it loads (system.cpp refuses one over 110 chars, and one carrying a
       double quote, which would also break --solar-log's quoted underfoot_src). So the room is
       the gap between that cap and 128, deliberate rather than measured to the last byte. */
    char v[128], w[64];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    auto head = [&](const char *title) {
        f.push_back(AtlasFact{ title, std::string(), true });
    };

    head("body");
    /* One word for what a body is, as a switch rather than a ternary chain: BodyType has
       six values now, and a chain makes any new one answer "planet" silently -- the exact
       contradiction DwarfPlanet and Comet were each added to avoid. A switch means the
       compiler notices instead. */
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
        // The pole IS the spin frame's +Y, and initial_orient carries the authored tilt
        // (tilt_azimuth turns the lean's direction, leaving its angle, so col1.y alone
        // gives the tilt).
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
            // The shell the loader actually BUILT, not the authored mode: a flat-sea body never
            // has one, and a mesh body has none until its heavy phase lands. This is the fact the
            // renderer uses, so e2e can pin it.
            if(b.ocean != nullptr) {
                line("ocean shell", fmt_dist((double)b.ocean_radius,
                                             v, sizeof v));
            }
        } else { line("seas", "none"); }
        /* authoredPeak(), not `amplitude`: on a mapped body the generator never
           multiplies the map by amplitude, so quoting the authored field stated a
           relief the world does not have (Earth: 8.0 km authored, 6.3 km of map)
           five lines above its own measured "highest ground" row. authoredPeak()
           is that estimate in one place -- a map answers its own peak metre plus
           the residual, a procedural body answers amplitude, a banded giant 0. */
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
               scale height to quote -- and the T/p/a below stop being implications of
               H and start being the authored profile. The row says where the LEVELS
               sit; the air itself reaches to the "atmosphere top" row above, which a
               layered body must author (top() has no H to multiply). */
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
            /* What the authored scale height IMPLIES rather than measures (#552
               A2): one exponential IS an isothermal atmosphere, so T, p and the
               sound speed follow from H and g with nothing extra authored. The
               word "isothermal" is on the line on purpose -- Duna reads 209 K /
               600 Pa / 229 m/s this way, and until #700 so did Laythe at 150 K /
               53 kPa, a temperature no field in that world's file ever chose. A
               warm datum is not a dial to turn on one exponential either, and the
               H it wants belongs to the body (H = Rs T0 / g): Laythe's 288.15 K
               datum wants 10.5 km THERE, and an isothermal column that tall leaves
               5.0x more air at the world's 105 km ceiling than the layer table it
               wears now does -- 3.3e-4 vs 6.5e-5 kg/m3, which is 528 Pa of q on a
               circular orbit there instead of 106 Pa. Reconciling
               them is a layer table, not a
               fudge -- and a body that HAS one (#552 A4) has these three read from
               the levels at the datum, which is why its label says "sea level" and
               not "isothermal".
               Kelvin first and Celsius as a gloss: the rest of this block is SI
               (Pa, m/s, kg/m3), the law is linear in the ABSOLUTE scale, and the
               Kelvin figure is what the tests and --atlas-dump pin. Celsius is there because
               "would I freeze" is the question a player actually asks. --drag-log
               prints plain K -- a log line gets parsed, and a second unit in a
               field is a parser's bad day. */
            const DragAtmosphere da = dragAtm(at, b);
            const double airK = airTemperature(da, 0.0);
            fmtRow(v, sizeof v, "%.1f K (%.1f C)", airK, celsiusOf(airK));
            line(at.layers.empty() ? "air temp (isothermal)" : "air temp (sea level)", v);
            fmtRow(v, sizeof v, "%.1f kPa", airPressure(da, 0.0) / 1000.0);
            line("air pressure", v);
            fmtRow(v, sizeof v, "%.1f m/s", airSoundSpeed(da, 0.0));
            line("sound speed", v);
            /* #724 rung D: whether this air is allowed to feel its ground, and how much.
               It has to be readable somewhere, or the number sits in a JSON only the tests
               consult. The row also says quietly what the two rows above imply: the air's
               DATUM is an authored profile figure, while the air a hull actually measures
               near the ground is that profile moved toward the ground by this fraction
               (weighted by how much air is overhead), which is why a pad's thermometer and
               this row can differ by a degree or two on Kerbin. */
            if(followAuthored(at.air_follow)) {
                fmtRow(v, sizeof v, "%.3f", at.air_follow);
                line("air coupling", v);
            } else {
                line("air coupling", "-");
            }
            /* WHAT the air is, not only how much of it (#552 A4b, #630). The mix is
               what a body authors; molar mass and gamma are what it resolves to, so
               these rows are the source and the three rows above are its consequences.
               One row per gas, biggest first -- the shares are the values, and the
               gas name sits in the label column so the rows align. A gas authored at
               zero is not news, so it is skipped rather than printed as "0%". */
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
            /* The share is the fact and the row is only the fact (2026_11_05 UI
               pass): the row used to add whether a jet runs here and, for a thin sky,
               what fraction of a rated intake the air delivers. That verdict is not
               the dossier's to print -- a turbine burns against oxygen, so the share
               plus the density rows above it already say what a CO2 sky means, and the
               engine itself answers for the rest: drag.h:jetEngine bills thrust and
               burn in flight (vehicle.cpp), which is where a pilot would rather learn
               it. "by mass" stays because the gas rows above are by MOLE: Earth is
               20.95% O2 by molecules and 23.1% by mass, and side by side with no unit
               that reads like a rounding bug. %.4g, not %.1f, for the same reason the
               gas rows use it: a trace atmosphere's oxidizer is a real number and
               "0.0%" reads as a display bug rather than as a cold fact. */
            if(at.oxidizer_share > 0.0) {
                fmtRow(v, sizeof v, "%.4g%% by mass", 100.0 * at.oxidizer_share);
            } else {
                fmtRow(v, sizeof v, "none");
            }
            line("air oxidizer", v);
            /* THE AIR'S OWN MOTION (#688), which until now reached no readout at all
               (#717): a body could author wind and its dossier would still describe the
               air as pressure, temperature and gas. One row per authored LEVEL, like the
               gas rows above, because a wind is a profile -- Venus drifts 1 m/s at its
               ground and 100 m/s at its deck, and the deck is where a hull would be.
               The altitude is the label because altitude is the axis the table keys on.
               Ground-relative, like the rows themselves: "100 m/s east" is how fast the
               air crosses the ground, not how fast it crosses a hull -- that second
               number is the airspeed, and it lives on the Surface window beside the
               ground speed so the two can be compared (#717).
               A row that answers for only part of the body (#767) says which part in its
               label: a 150 m/s belt and a polar row printed at the same altitude, with
               nothing to tell them apart, would read as one wind over the whole world. */
            /* Provenance first (#775). A generated field is a consequence of two published
               numbers plus the body's spin, not a published number, and this window is the
               one that quotes fact sheets -- so it has to say which is which. The scaling
               goes out with it because the reader's next question is "does that belt count
               look right?", and the answer needs Ro and the Rhines scale in hand. */
            const bool gen_wind = !at.wind_gen_law.empty();
            if(gen_wind) {
                char gv[176];
                /* A generated table is 2*belts + 1 bands (one straddles the equator).
                   Report BELTS PER HEMISPHERE, the same unit the --check diagnostic prints,
                   and when the answer is none say that instead of quoting a Rhines scale
                   that decided nothing. The budget case gets its own branch because the two
                   numbers travel apart: the Rhines scale asked for one count, the 64-row
                   cap granted another, and "rotation never constrains this flow" would be
                   the opposite of the truth (system.cpp warns at load for the same reason). */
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
            /* A generated table is one row per anchor per belt, which is dozens of rows --
               more dossier than anyone reads. Print the equatorial belt's profile, which is
               the strongest one by construction, and count the rest. An AUTHORED table
               prints every row, because an authored table is what the author claims. */
            int hidden_rows = 0;
            for(const WindLevel &wl : at.wind) {
                if(gen_wind && !(wl.lat0 <= 0.0 && wl.lat1 > 0.0)) { ++hidden_rows; continue; }
                char lab[96];
                const bool all_lat = (wl.lat0 == -90.0 && wl.lat1 == 90.0);
                const bool all_lon = (windRowSpanDeg(wl) >= 360.0);
                /* A band across the antimeridian is stored as a start plus an eastward
                   width, so its far edge is 370 for what the author wrote as 10. Echo the
                   authored number, not the internal one. */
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
                /* The rising component (#767) prints only when a row actually has one.
                   Nothing in utils/rss/html publishes a large-scale updraft, so a permanent
                   ", up 0" on every wind row would be the axis advertising itself. */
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
        /* The deck is authored, baked, rendered -- and until now reached no readout at
           all: its altitude is the very number #719's loader warning compares against
           the relief, its coverage is why Earth and Venus look the way they do from
           orbit, and the Surface Map's ground albedo silently disagrees with the
           "bond albedo" row below because the deck is in one and not the other. */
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

    /* STARLIGHT (#687). What the star sends this body, what the body authors back to
       space, and the temperature those two imply -- the same four columns --solar-log
       prints per part, stated once per body here, and the reason the dossier used to
       have nothing to say about the sun.
       The distance is the MEAN orbit of the nearest ancestor that orbits the star, so a
       moon reads its PLANET's orbit: its own distance to the sun swings over its month
       and no single number there is honest. The flux is top of air and unshadowed -- no
       extinction, no eclipse (solar.h states why both are deliberate).
       "bond albedo" says WHICH albedo, because a ring's albedo a few rows up is a visual
       brightness with the opposite convention (terragen.h). Absent values dash, never
       print 0.0: A = 0.0 is a real reading -- a body that absorbs everything the star
       sends, the hottest case in the game -- and #727 pinned that distinction end to
       end; the same absent-reading law covers surface temp, where 0 K is "not authored"
       (Pluto and Titan author no ground reading).
       The black-body row is a global-mean CEILING, not a forecast: (1-A)S/4 = sigma T^4,
       a sphere radiating the planet's whole area. The gap to the authored surface
       temperature is what an atmosphere and a rotation do, which nothing here models --
       Earth's own sheets state 254 K implied under 288 K mean, and that 34 K gap IS the
       greenhouse. Both rows print, labelled, so the difference is visible instead of
       silent; #730's law again -- figures that belong together must be reconcilable, and
       the case recomputes one from the other two rather than trusting the print. */
    head("starlight");
    const TerrainBody *sun = nullptr;
    const Frame *link = nullptr;      // the frame whose parent IS the star
    for(const Frame *f = b.frame; f != nullptr; f = f->parent) {
        if(f->parent == nullptr || f->parent->body == nullptr) { break; }
        if(f->parent->body->isStar()) { sun = f->parent->body; link = f; break; }
    }
    if(b.isStar()) {
        /* A star's authored T is its PHOTOSPHERE -- the one number every flux in the
           system follows from, L = 4 pi R^2 sigma T^4 -- not a ground a radiometer sits
           on. That is why --solar-log dashes these columns inside a star's SoI (a star's
           ground_T would be a 1 bar depth, and its albedo and bb_T have no meaning) while
           this row reports the value, and why there is no black-body row here: a star IS
           the black body. */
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
            // Values only in the atlas (#759): how a figure was obtained -- measured, or a
            // geometric albedo times a phase factor, or borrowed from an analogue -- is the
            // generators' business. It rides in res/systems/*.json (albedo_src), prints in
            // --solar-log, and is asserted by unit tests that read the JSON.
            fmtRow(v, sizeof v, "%.3f", b.surface.bond_albedo);
            line("bond albedo", v);
        } else { line("bond albedo", "-"); }
        /* derivedBlackbody_K answers 0.0 for "cannot be derived" (no authored albedo, no light
           in range), so the sentinel never reaches blackbodyTemperature's assert and this row
           has one dash to print rather than a guard of its own (#744's lesson: the guard is
           part of the law). The gloss spells out the convention the way the air rows spell
           "(sea level)": a global mean for an airless, evenly radiating sphere, NOT a forecast
           for this body's ground -- "no air" is the honest word for why Earth's 255 K sits
           under its authored 288 K. */
        const double bb = derivedBlackbody_K(flux, b.surface.bond_albedo);
        if(bb > 0.0) {
            fmtRow(v, sizeof v, "%.1f K", bb);
            line("black-body temp", v);
        } else { line("black-body temp", "-"); }
        /* #738: a banded giant has no surface, and the corpus never claims one -- the row it
           authors is "Temperature at 1 bar" (utils/rss/html, and #689's note that this IS our
           datum level). So the giant's rows say LEVEL and the difference says ARITHMETIC.
           Calling the gap a "greenhouse" on a giant is a mechanism claim the data does not
           support: Jupiter radiates ~1.6x what it absorbs, which is internal heat, and the
           number this row prints for it is not a greenhouse at all. */
        const bool giant = b.surface.bands;
        if(thermalAuthored(b.surface.temperature)) {
            fmtRow(v, sizeof v, "%.1f K (%.1f C)", b.surface.temperature,
                     celsiusOf(b.surface.temperature));
            line(giant ? "temp at 1 bar" : "surface temp", v);
            // The gap, rather than a paragraph about it: two rows the player can read
            // against each other, and the subtraction between them. Positive is what an
            // atmosphere is worth on this world (Earth +33 K, the number the RSS sheets
            // imply without ever stating it); near zero says the authored reading and the
            // airless mean agree, as they should on a bare rock (Mars -3 K). Nothing here
            // MODELS this -- the surface temperature is authored, and #728 is parked on
            // exactly that question -- so the row reports a difference instead of
            // pretending a greenhouse exists in the sim.
            if(bb > 0.0) {
                fmtRow(v, sizeof v, "%+.1f K", b.surface.temperature - bb);
                line(giant ? "level - airless mean" : "greenhouse gap", v);
            } else { line(giant ? "level - airless mean" : "greenhouse gap", "-"); }
        } else {
            line(giant ? "temp at 1 bar" : "surface temp", "-");
            line(giant ? "level - airless mean" : "greenhouse gap", "-");
        }
        /* #724 rung C: the SWING this file authored, as the two ends a player can read
           against the source's own night/day pair. They are not two free numbers: one knob
           and the anchor force both ends (src/groundtemp.h), which is what made a stated
           pair a test the generator could fail -- the row prints the knob so the pairing is
           checkable. The anchor is named because a DERIVED one (a world nobody states a
           ground temperature for: the Moon) is a different claim from a stated one (#722).
           No authored swing means the row dashes, NOT the anchor printed twice: a source
           that says nothing about night and day did not say they are equal (#726/#727).
           After #749 a dash is rare -- both generators price a knob for every ground they can
           anchor -- so what dashes is a body with no ground (the `bands` rows) or no anchor,
           and the words beside a printed swing say which rule priced it. */
        const double airT = airDatum_K(b.surface.atmosphere);
        const GroundAnchorRung anchorRung = groundAnchorRung(b.surface.temperature, airT, bb);
        const double anchor = groundAnchor_K(b.surface.temperature, airT, bb);
        if(anchor > 0.0 && evenShareAuthored(b.surface.even_share)) {
            /* Values only (#759). The two ends, the anchor and the knob that ties them all
               live in the JSON; which rung priced the knob (fitted from a stated pair, a
               default rule, a stated no-range) is provenance, and it is asserted by unit
               tests against the JSON rather than by a parenthetical here.
               No authored swing still dashes rather than printing the anchor twice: a source
               that says nothing about night and day did not say they are equal (#726/#727). */
            const double f = b.surface.even_share;
            fmtRow(v, sizeof v, "%.1f to %.1f K",
                     groundTemperature(anchor, f, 0.0),
                     groundTemperature(anchor, f, 1.0));
            line(giant ? "level swing" : "ground swing", v);
            /* #830: the third knob of this law, printed beside the swing it modifies. The two
               kelvin above are the LAW's ends -- one anchor and one even share force both, and
               #724/#735's identity `(day/T0)^4 + 3 (night/T0)^4 = 4` is pinned against them --
               so they stay exactly as they are. But a body that authored a phase lag never
               paints its hot end: at the map's epoch rail Dres measures a 205.6 K law end against
               a 190.4 K palette (e2e render/794-b; the row above is the MEAN orbit, which is why
               its end reads 220.0). A reader handed only the swing cannot tell which of those two
               numbers the world actually wears, which is #793's "a labelled colour the world
               never wears" wearing a dossier's clothes.
               The angle is radians of PHASE as authored (four decimals, the same precision the
               Surface Map's `lag_tau=` prints), then what that angle DOES to the ground: how far
               past its sun the hottest ground sits. Absence dashes; a stated 0.0 prints the zero
               it claims (#727). */
            if(lagTauAuthored(b.surface.lag_tau)) {
                const double sd = b.cal.solar_day_seconds;
                char dv[32];
                if(sd > 0.0) {
                    /* atan(tau) is the phase the ground carries, and it is an UPPER bound on what
                       the map shows: a polar-day row lags exactly that much, a day/night row less
                       (Dres: atan = 47.8 deg, the row's measured peak_deg= is +42.6). Hence "up
                       to". What this row does NOT print is tau's own time constant, phase / omega
                       -- 1.70 h at Dres, 1.5x the 1.15 h the player can measure on the map, and
                       hours invite the reading "this ground peaks 1.70 h after noon" that the row
                       would then be lying about.
                       The day is the MEASURED mean solar day (b.cal.solar_day_seconds from
                       measureSolarDay), never b.cal.rot_ang_speed's sidereal period -- the exact
                       trap that makes an author type `lag_tau: 14` meaning 14:00 (authored.h).
                       measureSolarDay does fall back to the sidereal period when there is no sun
                       in range or the sun never sweeps the hull (a star-synchronous body); the
                       pricing pass refuses a lag on either, so the fallback never reaches here. */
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
            /* #836: what that law LEAVES once the lag has spent part of the swing. The two
               kelvin of `ground swing` above are the LAW's ends -- pinned by #724/#735's
               identity, and nothing here moves them -- but a DAY/NIGHT row never reaches them:
               the same first-order filter that carries the phase flattens the row too
               (groundtemp.h: peak-to-trough 0.74 of the forcing at tau 1, 0.17 at tau 2 pi).
               A latitude that is dark for the whole rotation is the exception and the row says
               so by what it prints: groundLagRow's kPolarNight branch answers 0 for every tau,
               so the coldest ground on a lagged world can be the law's cold end after all
               (Dres's map paints 50.09 K against this block's 53.6 K law end, and the map's
               hot end 190.40 against 205.63). That is why this row prices ONE latitude rather
               than claiming the sphere: the Surface Map measures the sphere as `temp_ramp=` and
               the atlas cannot bake a map to fill one line.
               The named epoch is the equator at equinox -- the widest day/night row a world
               has, and the same question for every world -- priced by the very groundLagRow +
               groundTemperature the map sweeps, at this dossier's mean-rail anchor, which is
               the anchor utils/ground_model.py:lag_phase priced the tau at. So it is the map's
               arithmetic rather than a second model of it.
               SEA LEVEL, said out loud in the value: the map adds Surface::relief_K per pixel
               and this row does not, because the equator's own height is procedural rather than
               authored, so a summit's pair is this one colder by what `ground at peak` prints.
               PRESENT ONLY WHERE A LAG IS ACTIVE (tau > 0): a world that authored none has ends
               equal to the swing row above to the digit, and a stated 0.0 says the same thing,
               so printing them again is a second copy of a row the player just read. A banded
               giant cannot reach this branch at all -- src/system.cpp refuses a lag there -- so
               the label needs no `level` twin.
               Sampling, not solving: a day/night row's peak sits somewhere inside its lit arc
               and the closed form does not say where, so this walks 720 hour angles. A step of
               0.5 deg misses a smooth maximum by at most |y''| * step^2 / 2 -- with y'' of
               order one and step 0.0087 rad, parts per 100,000 of the forcing, far under the
               tenth of a kelvin this row prints. If a future body ever makes that claim false,
               720 is the knob to raise, and science/830's narrowing-with-tau pin reddens first. */
            /* The forcing pair this world's rows actually answer. 0.0 and 1.0 -- the law's own
               ends -- unless a lag is active, in which case the sampled pair computed below.
               Only the rows that claim what a PLACE WEARS read this; `ground swing` above keeps
               0.0/1.0 because #724/#735's identity closes on the law, not on the weather. */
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
            /* #793: where relief is live, the anchor is a DATUM statement -- the ground at this
               body's sea level, which the two ends above swing around, and NOT the coldest ground
               the map paints. Saying so in the label is the same rule #552 pinned for
               `air temp (sea level)`; where there is no height term to speak of (no air, an
               isothermal column, a banded giant) the label stays plain, because there the datum IS
               the whole answer and a parenthetical would claim a distinction the file has not
               drawn. */
            const bool relief_here = b.surface.reliefOn();
            /* #801: #722's rule -- a computed figure announces itself at the readout -- was
               obeyed by the Surface Map's legend and not by this row. In this file most worlds
               fall past the air datum to rung 3, the black-body this star's light and their own
               albedo imply, and their `ground anchor` printed in the same typography as Earth's
               stated 288 K. So the anchor carries the map's own words (groundAnchorSource, so a
               mean SOLVED from a stated range credits the range rather than calling itself a
               stated mean -- which is why the Moon's row, on rung 1, is not bare). What stays
               bare is an anchor with nothing left to say: a stated ground whose file gives no
               provenance string, or the datum of the air sitting on it. Naming the source on
               those worlds costs width on every row to say something the number already is, and
               silence about a sourced figure is not the confusion #722 is about. */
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
            /* The same law at the top of this world's relief: a TEMPERATURE pair, not a delta.
               The row above is a swing, so `-44.5 K` printed against it reads as a reading of the
               summit -- and it was a delta, the height term alone, which is a number no player can
               use without adding the row above in their head.
               The height is authoredPeak(), one height everywhere: the corpus test
               (tests/test_belts.cpp) prices the same peak, and it is a place the body actually has.
               max_height, which this row used at first, is a 1.05x SHELL BOUND (terrain.h) that no
               point on the body reaches -- it priced a "summit" 400 m above Earth's highest ground
               and disagreed with the test that was supposed to guard it. */
            if(relief_here) {
                const double peak = (double)b.surface.authoredPeak();
                const double off = b.surface.relief_K(peak);
                const bool lagged = lagTauActive(b.surface.lag_tau);
                char hv[32];
                /* #840: a lagged world does not wear the law's ends, so its summit cannot be
                   priced from them. Until now this row did exactly that -- groundTemperature at
                   forcing 0 and 1 plus the lapse -- which on AltoFrio printed 97.2 to 319.9 K
                   beside a map painting 99.19 to 316.53 and a lag row that had just said a
                   quarter of that swing is gone (222.7 K of swing, 168.7 K of it left). Neither
                   printed number belongs to a pixel, and the cold one is the very pairing the
                   sweep refuses for its palette: "the darkest light on the tallest mountain"
                   invents a place (surfmap.cpp, #794). So the summit takes the worn pair the
                   equator row samples and shifts it by the height term -- one star-independent
                   term, so both ends move together and the span stays the sea-level span.
                   Its value names the epoch, which travels with the forcing pair (#793's datum
                   rule); it does NOT name the latitude, because authoredPeak() is one height
                   body-wide while the pair is the equator's, so this is the tallest ground
                   standing in the equator's weather. That half-fiction predates this row (the
                   height was always one height), and a per-season or per-latitude answer is
                   #835's question, not this row's.
                   An unlagged body has no lag to wait for: worn_ylo/worn_yhi are exactly 0.0 and
                   1.0 there, so its arithmetic and its text are bit-identical to what they were
                   (science/724's Earth row still reads 240.6 to 259.2 K at 6.5 km). Nothing in
                   res/systems/ksp_system.json reaches the lagged path yet -- none of its seven
                   lagged bodies authors a lapsing column, so all seven print no summit row at
                   all -- so the pin is a fixture: science/840 against AltoFrio's own Surface Map. */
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
    /* Plane tilt in three references, because for a moon of an inclined planet they differ:
       Bop authors orb_incl 15 deg against JOOL's plane, itself 1.30 deg off the system
       plane. (ecl) is the SYSTEM plane -- what the flight readout and the map's Ecliptic
       view measure in. (parent) is what "incl_ref": "orbit" authors against; (eq.) is the
       parent's EQUATOR. */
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
    /* Node and periapsis longitude in the SYSTEM plane (RefPlane{}: +Y normal, +X zero
       longitude) -- the reference the flight readout uses on Ecliptic. Dashed when
       undefined: an orbit IN the plane has no node, a near-circular one no periapsis
       direction. The authored node lives in the PARENT's plane, so it joins the list
       whenever it differs. */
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

/* A station row's dossier (#886): where the thing is, in the same words the body
   dossier uses for a rail. The state is the AUTHORING read back -- epochPos/epochVel
   are what placement built from the JSON's circular spec and what tickPose propagates
   each tick, so a row disagreeing with the flight readout or with the map's ring
   (#872) means the placement or the driven pose is wrong, not this text.
   Altitudes are above the host's mean sea level, like ORBITAL's PeA/ApA (#405). */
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
           this is the authored "inc_deg" read back. The equator is the only plane a
           station author measures against -- a station has no parent rail to tilt from. */
        line("plane tilt (eq.)", fmt_deg(acosUnit(o.h_hat.y), v, sizeof v));
        line("attitude", b.attMode == buildingorbit::Mode::BodyFixed
                           ? "body-fixed (nadir)" : "sky-fixed");
        if(b.spinRate != 0.0) {
            line("spin period", fmt_time(std::numbers::pi * 2.0 / std::fabs(b.spinRate),
                                         v, sizeof v));
        }
    } else {
        /* A balloon platform: no conic, and the air branch of placement never sets
           attMode -- the deck rides the ENU basis at its lat/lon (buildingair.h).
           Printing "body-fixed (nadir)" here would describe a law this building does
           not run, so attitude and spin stay with the orbital case. */
        line("altitude", fmt_dist(b.airR - host.seaLevelRadius(), v, sizeof v));
        line("latitude", fmt_deg(b.airLat, v, sizeof v));
        line("rides wind", fmt_speed(b.airEast, v, sizeof v));
        line("deck heading", fmt_deg(b.airHeading, v, sizeof v));
    }
    // The SoI bubble a ship comes to rest inside (#850) -- why the deck is landable.
    line("bubble", b.frame != nullptr ? fmt_dist(b.frame->soi, v, sizeof v) : "-");
    if(b.hasFlag("VAB_LAUNCH_PAD")) { line("launch pad", "yes"); }
}

/* A ground site's dossier (#1294): where the strip is, which way it points, and what the
   wind pays across it. #886 kept surface buildings out of the atlas -- "a pad has a place
   on the ground, the Surface Map pins it, and the VAB lists the ones you can launch from".
   The last of those three is now the problem: the VAB top bar is crowded, and a site's
   facts are reference material rather than launch flow, so they live here instead. Only the
   row KIND changes. A site row is not a station row: the Orbital Map does not mark it, and
   the body's (S) marker and stations= count stay the driven set the map marks (#872/#886),
   which is what lets a case hold the two sets apart.
   The bearing is the DERIVED one (buildings.h:stripWind), not the authored heading_deg --
   that field is a spin about local up off faceAlong's discrete axis pick, not a compass
   reading (#1279), so quoting it would lie about a compass. The derived number IS the hdg=
   the RUNWAY spawn branch stands a gear'd hull at (vehicle.cpp:1305), so the atlas row and
   the flight telemetry are one quantity measured two ways.
   Absences dash rather than print 0.0 (#568): a pad has no deck axis, and a body with no
   wind table has no along/across pair. Both would otherwise read as a measurement of
   nothing, which is how a player picks a strip across the wind and loses a wheel (#1290). */
void siteDossier(const StaticBuilding &b, const TerrainBody &host,
                 std::vector<AtlasFact> &f) {
    char v[128];
    auto line = [&](const char *label, const char *value) {
        f.push_back(AtlasFact{ label, value, false });
    };
    line("about", host.name.c_str());
    /* The placed site carries its up direction, not a lat/lon pair (terrain.h), so the
       row inverts it back through the same equirect law the Surface Map bakes pixels with
       -- the number here and the pixel the map marks cannot come apart. Longitude is the
       wrapped [0,360) spelling that file uses, same as [surfinfo]'s lon=. fmt_deg takes
       radians, so these two snprintf instead of converting back at the call site. */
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
    /* Spelled out rather than signed: "wind across deck -4.4" asks the reader which way a
       minus points, while "4.4 m/s from the right" is the call a pilot makes. +across blows
       toward a pilot facing down the deck, so it reaches them from their left -- the same
       reading as [grndlog]'s arm= and the wheel-force table's Fright= (#1290). */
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

// Walk the frame tree from `b`, one row per body (tree order) plus one row per
// station under it. A body's inertial frame has TWO kinds of children: its OWN spin
// frame (rotating -- skipping it is what keeps this from recursing forever) and the
// inertial frames of the bodies that ORBIT it.
// `seen` guards a cyclic orbit pair in the data (#129).
// `f` (#1334) decides which row CLASSES get built at all, so the window's list and
// --atlas-dump share one answer. It does not decide what the game knows: the body
// row's stations=/sites= counts are taken before the filter, and a hidden class takes
// its dossier section with it (no strips shown anywhere in the view when "runways" is
// off), which is what a player who hid them asked for.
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

    /* #886: the stations the player is looking for. The SAME set the map marks
       (collectMapStations, #872) -- a DRIVEN building, orbital or air. Requires a
       conic-or-wind to describe, hence the orbMu gate beside the orbital one.
       #1294 adds the other half: the buildings standing ON the body. They are not
       stations and are printed as `site` rows, so the set-equality against --mapbldg
       that #886 leans on still compares the atlas's station rows to the map's marks. */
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
        /* One vocabulary with the VAB picker and the target list (#1282): siteKindTag
           says "runway" or "pad" and declines for a driven site, which already reads as
           itself through --mapbldg's orbit / air. */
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
        /* #1334: the filter drops the ROW, not the fact above it. A ground row's kind
           is the same tag the VAB picker and the map use (#1282), so "runways" and
           "pads" here are those words and nothing else. */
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
    /* #1329: a site row carries a strip's figures, but reaching them costs one click per
       strip, and "which of these could I actually take off from today" is a twenty-question
       game on Earth -- #1290 says that question decides whether the run ends on its nose. So
       the body's own dossier lists its strips, worst across the deck first: one row each, no
       clicking, and the sort is what makes twenty rows readable.
       stripWind is recomputed here rather than carried out of siteDossier, which keeps the
       pair identical to the site row's by construction; this runs once per scene entry
       (buildAtlasRows), not per frame. A body whose air authors no wind dashes the pair the
       same way the site row does, and sorts last -- there is nothing to compare. */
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
        /* #1334: "moons" is the authored class (system JSON "type"), not a guess from
           depth -- Kerbin orbits the star and is not a moon, so hiding moons must not
           hide the home planet. A hidden moon takes its own moons with it: skipping the
           recursion is what makes that true rather than a second rule. */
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

    // Covered study-slots per body: recovered findings only, counted per family+situation.
    // BIOMES are NOT separate slots here (that needs the heavy phase's max height), so a
    // biome-rich body reads LOWER than its true surveyed fraction -- the % is a floor.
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

        // Selection = a body name, or a station's building id (a string, not an index, so it
        // survives the rows being rebuilt). Default to home, else the first body. First match
        // wins, so an id that shadowed a body name would open the body -- no shipped id comes
        // close to one.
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

        /* The Δ, × and — in the rows below render in the bundled
           DejaVuSansMono; a --font override lacking them would show tofu.
           #1334: the tree had no filter, and Earth's 34 ground rows bury the two
           stations (#886) and every other planet. Four checkboxes take the old
           "select a body, station or site:" line -- the list shows what it is once
           you can see it. They write g.atlasFilter, the same state --atlas-hide seeds
           and --atlas-dump reads, so a scripted click and a filtered dump are one
           switch and not two. */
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
                /* A station has no research tier, no approach Δv and no study slots --
                   its dossier is where it IS, which is all in row->facts. Printing the
                   three body rows would be three dashes pretending to be measurements.
                   Neither does a ground site (#1294): a strip is not a destination with a
                   transfer Δv, it is a place on a body the player is already standing on. */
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
    /* #1334: name what is NOT in this dump. Printed only when a class is hidden, so a
       default dump stays byte-for-byte what the existing cases pin -- and a filtered one
       can never be read as "this system has no strips". */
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
            /* One station per row (#886), indented under the body it hangs off, and id /
               kind in --mapbldg's words (#872) so both dumps name a station the same way.
               The display name is quoted: it can hold spaces, and a reader (or a regex)
               should not have to guess where it ends. */
            printf("[atlas]   station id=%s kind=%s name=\"%s\"\n",
                   r.rawName.c_str(), r.stationKind.c_str(), r.title.c_str());
        } else if(r.site) {
            /* A ground site (#1294), in siteRowLabel's words (#1282). Deliberately NOT
               "station": #886's case holds the atlas's station rows equal to the map's
               marks, and a strip is not one of those. `id` is the building id, which is
               what find_launch_site and the save resolve, while `name` is what the player
               reads -- both, because a case pins the id and a human reads the name. */
            printf("[atlas]   site id=%s kind=%s name=\"%s\"\n",
                   r.rawName.c_str(), r.stationKind.c_str(), r.title.c_str());
        } else {
            printf("[atlas] %s weight=%s approach_dv=%ld discovered=%d%%",
                   r.rawName.c_str(), r.valueWord.c_str(), r.dv, r.discovered);
            /* The "(S)" the window draws beside a host body's name, in the face a test
               can read. Omitted at zero: most bodies have none, and printing 0 on all of
               them would be noise in a 40-row dump. */
            if(r.stations > 0) { printf(" stations=%d", r.stations); }
            // The count of strips and pads under the body, same rule (#1294).
            if(r.sites > 0) { printf(" sites=%d", r.sites); }
            printf("\n");
        }
        // A station's facts sit one rung deeper, the way its row does in the tree.
        const char *ind = (r.station || r.site) ? "    " : "  ";
        for(const AtlasFact &fa : r.facts) {
            if(fa.header) { printf("[atlas] %s[%s]\n", ind, fa.label.c_str()); }
            // 26 wide: the longest label is now "ground anchor (sea level)" at 25 (#793), which
            // overflowed the old 22 and pushed its own value -- and only its own -- four columns
            // out of line. The column is a column: bump it rather than shorten a label that is
            // the whole point of the row.
            else { printf("[atlas] %s%-26s %s\n", ind, fa.label.c_str(),
                                            fa.value.c_str()); }
        }
    }
    fflush(stdout);
}

/* The #872 half of --map-dump: what the map windows mark, and whether one actually
   marked it this frame. The maps emit nothing else, so this is the only face a case
   can pin. Rows carry the mark's pos AND the building's placement anchor in the same
   frame: on a circular orbit the two radii are equal, so a radius check cannot tell a
   live marker from one frozen at placement -- the distance between these can. */
static void dumpMapStations(Game &g, TerrainBody *focus) {
    /* Written by drawMapStations along with the imgui frame that drew it. The hook
       fires after the state pass and before the next NewFrame, so an equal frame means
       a window marked these in the frame that just finished; drawn=-1 says none did,
       which is the difference between "the maths would mark" and "the map marks".
       Sim time cannot answer this: --time-accel 100 burns ~1.7 s of sim per frame, so
       fresh marks would read stale, and a paused game burns none, so a window that
       closed a minute ago would read fresh. */
    const bool fresh = g.map.station_marks_frame == ImGui::GetFrameCount()
                    && g.map.station_marks_focus == focus;
    const int drawn = fresh ? g.map.station_marks : -1;
    for(const MapStationMark &s : collectMapStations(focus)) {
        /* An orbital building's epoch state IS its placement anchor and never moves, so
           printing it next to pos says whether the mark rides the driven pose. An air
           platform has no such anchor: its pose comes from the wind law, and epochPos
           is not part of it -- printing (0,0,0) there would be a lie waiting to be
           pinned. */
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
    /* Stations first, and through the same focus rule both map windows use
       (ship ? ship->m_parent : g.home): the Tracking Station marks a station with no
       ship flying, so a dump that insisted on a ship would report less than the screen
       shows. */
    dumpMapStations(g, ship ? ship->m_parent : g.home);
    if(!ship || !ship->m_parent || !ship->m_parent->frame) {
        // Say so: a silent no-op reads as "the map has no basis to report".
        printf("[mapdump] no active ship, nothing to dump\n");
        fflush(stdout);
        return;
    }
    Frame *focus_frame = ship->m_parent->frame;
    /* Four slots, but the target slot only exists while a transfer target is
       picked: printing the ecliptic fallback under a "tgt" label is the exact lie
       uiRefPlane refuses to print, so drop the row. */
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
        /* The AN/DN markers the map draws for this slot (orbit.h
           orbitNodePoints), or "-" when the slot has no crossing to mark --
           which for the Orbital slot is always: an orbit does not cross its own
           plane. Pinning which slots get markers is the only way to catch the
           map being handed the wrong plane, since every slot's picture still
           looks plausible. */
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
                /* A dot in this kerbal's own colour (crew.h): the suit's
                   texture is one flat green that the tint recolours per person,
                   and only a walking kerbal is drawn at all, so this row is
                   where the cast is legible as people. The dot hangs off the
                   cell's cursor and a Dummy reserves its room, so the table
                   still lays the row out itself. */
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
        /* The fully lit shade this kerbal's suit wears (crew.h) -- the same
           byte the Staff Lounge's dot is filled with. Appended after `where`
           so the suite's existing per-row EXPECTs keep matching;
           tests/test_roster.cpp pins the palette itself. */
        const glm::vec3 c = p.complexion();
        printf("[staff] %s skills=%d/%d/%d where=%s shade=%02x%02x%02x\n",
               p.name.c_str(),
               p.skill[SkillPiloting], p.skill[SkillScience],
               p.skill[SkillEngineering], where,
               shade8(c.r), shade8(c.g), shade8(c.b));
    }
    fflush(stdout);
}

/* --stage-dump (#1009): the staging tree as text. One [stagetree] line per part
   with its label and what a press would actually DO to it, then one summary line.

   Why: nothing printed a per-part stage label before, so a change to staging --
   a loader rule, a future editor's bulk renumber -- had no witness a test could
   assert against, and the only way to observe a VAB staging edit was to click
   pixels and read the widget. The `responds=` column is what makes a mis-staged
   build legible: most labels are decoration today, and a label that answers to
   nothing is exactly the thing a player cannot discover by flying.

   Two sources behind one format, because the two things worth pinning differ: the
   VAB build (what an edit did) and the active hull (what a shipped file says).
   The VAB build wins when it holds parts, and every dump names which it read.
   `BuildShip::parts` is construction order, so a parent line always precedes its
   children (shipdef.h's BuildShip note, asserted by the staging walk at
   staging.cpp:758-759).

   Neither pass goes through a ShipDef: a ShipDef's parts array also carries the
   fuel-link pseudo-parts, and toShipDef hands each of those stage=1
   (shipdef.cpp:1972-1978), which would print as phantom rows. */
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
        /* A BuildShip view of the hull, so the checker below runs on the live ship as
           well as on an editor build. It reads def, parent and stage only -- the same
           three stageSnapshot() (vehicle.cpp) feeds the staging plan -- and `parts` is
           parent-before-child, so an index map resolves every edge. */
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

    /* The press count the labels imply. The counter starts at the highest label
       and steps down one per press, stopping at the lowest (vehicle.cpp:2457-2458
       and advanceStage at :3128), so a stray 9 on a ship whose parts answer at 1
       and 2 is EIGHT presses -- seven of them doing nothing, and no engine lit
       until the counter grinds down. That is what the box cannot show a player
       (#1015), so the dump says it.

       "inert_parts", not "silent": the checker below uses silent for LABELS that no
       press can act on, and this counts PARTS that answer to nothing -- a hull can
       have ten inert parts and no dead press. Two lines apart, one witness, so the
       two names have to differ. */
    printf("[stagetree] labels=%u..%u presses=%u inert_parts=%u/%u\n",
           lo, hi, hi > lo ? hi - lo : 0u, nInert, nParts);

    /* And the verdict on that order (#1010) -- the rows above say what the ship costs,
       these say whether the numbering does what the author meant. Same prefix so one
       witness covers both. */
    if(checkSrc != nullptr) {
        std::vector<std::string> warns;
        validateStaging(*checkSrc, warns);
        for(const std::string &w : warns) { printf("[stagetree] %s\n", w.c_str()); }
    }
    fflush(stdout);
}


// gameui_map.cpp -- the orbit map, the Tracking Station windows, and --map-dump.
// Split out of gameui.cpp (#1464): three windows that share one geometry -- the
// plane basis, the rail caches, the body/station/belt markers -- drawn once per
// frame into an ImDrawList, plus the dump that prints the same basis it draws.

#include "gameui.h"
#include "gameui_map.h"   // orbit_caches / syncShipView, shared with gameui.cpp

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <format>
#include <functional>   // std::less: comparing unrelated void* keys
#include <map>
#include <numbers>
#include <string>
#include <vector>

#include "game.h"         // g.* everywhere: gameui.h only names Game, so this TU asks.
#include "constants.h"    // kSurfaceModeAlt (the HUD's surface/orbital flip), map zoom bounds
#include "frame.h"        // Frame: the focus frame the map's plane basis comes from
#include "gameui_share.h" // kStationRgba / siteKindTag: one cyan, one tag, one octant
#include "orbit.h"        // OrbitElements: the AN/DN markers and the rail geometry
#include "orbitmap.h"     // OrbitMap + contrastingColor
#include "orbitsample.h"  // OrbitSampleCache + open-arc sampling
#include "render.h"       // updateShipView (re-take a stale g.hud.view snapshot)
#include "scene.h"        // SceneId, SceneFrame, Backdrop
#include "system.h"       // list_systems
#include "terragen.h"     // the surface a station row is measured against
#include "terrain.h"      // TerrainBody: bodies, pads, debris belts
#include "transfer.h"     // the transfer overlay's leg types
#include "transferplanner.h" // g.xferPlanner: the map draws the armed plan
#include "ui.h"           // the window helpers the map's controls sit on
#include "uiinput.h"      // uiCombo: a Combo --ui-click can otherwise not name (#251)
#include "uiwins.h"       // drawWin / the window ids
#include "vehicle.h"      // Vehicle: whose conic the map follows, dragAtm for its rows

#include "../middleware/imgui/imgui.h"

// GLM's gtx extensions (glm::angle in the map's plane rows) hard-error without this.
#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/vector_angle.hpp>

// Cached orbit samplings keyed on the object's pointer; valid only
// while it is on a fixed Keplerian conic. Declared in gameui_map.h: the readout
// strip in gameui.cpp samples the same conics (one table, not two).
std::map<const void *, OrbitSampleCache> orbit_caches;
// Entries pruneOrbitCaches has dropped since boot: the per-pass count alone hides a
// prune that lands between two --map-log rows (#1471).
static size_t rail_prunes_total = 0;
static int rails_epoch = -1;

/* g.hud.view is the state pass's snapshot and the imgui pass can switch ships
   mid-pass: later windows would read another ship's snapshot, or zeros (#235).
   Re-take on a mismatch. */
void syncShipView(Game &g) {
    if(simWorld().ship != nullptr && g.hud.view.ship != simWorld().ship) { updateShipView(g); }
}

/* Every key the table can legally hold: hulls, bodies, and the pads bodies carry.
   A keyed thing missing here (or a sample site absent from this list) reddens
   --map-log's pruned= column, which then runs non-zero every frame. */
static void collectRailKeys(Game &g, std::vector<const void *> &out) {
    out.reserve(simWorld().vehicles.size() + g.sys.bodies.size());
    for(Vehicle *v : simWorld().vehicles) { out.push_back(v); }
    for(TerrainBody *b : g.sys.bodies) {
        out.push_back(b);
        for(StaticBuilding *p : b->pads) { out.push_back(p); }
    }
}

void pruneOrbitCaches(Game &g) {
    /* A new world invalidates every key at once, and the arriving bodies/pads/hulls can
       land on the addresses the old ones vacated -- same reason resetWorld nulls
       map.fit_body, same counter surfmap.cpp watches (#296). Costs one re-solve. */
    if(rails_epoch != g.cache_epoch) {
        orbit_caches.clear();
        rails_epoch = g.cache_epoch;
    }
    static thread_local std::vector<const void *> live;
    live.clear();
    collectRailKeys(g, live);
    // Unrelated pointers: std::less, not <, which void* does not define.
    const auto lt = std::less<const void *>();
    std::sort(live.begin(), live.end(), lt);
    size_t pruned = 0;
    for(auto it = orbit_caches.begin(); it != orbit_caches.end(); ) {
        if(std::binary_search(live.begin(), live.end(), it->first, lt)) { ++it; }
        else { it = orbit_caches.erase(it); pruned++; }
    }
    rail_prunes_total += pruned;
    if(g.args.map_log && simWorld().logDue(kGateMap, g.logClockMs(), simWorld().orbit_log_interval_ms)) {
        printf("[maprail] t=%.1fs rails=%zu hulls=%zu keys=%zu pruned=%zu total=%zu\n",
               simWorld().time, orbit_caches.size(), simWorld().vehicles.size(), live.size(),
               pruned, rail_prunes_total);
    }
}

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
    static thread_local std::vector<glm::dvec3> cpts;
    cpts.clear();
    cpts.reserve(n + 1);
    cpts.push_back(cpos_p);
    for(size_t j = 0; j < n; j++) { cpts.push_back(cpts_p[(start + j) % n]); }
    static thread_local std::vector<glm::dvec3> cpts_f;
    cpts_f.clear();
    cpts_f.reserve(n + 1);
    for(const glm::dvec3 &p : cpts) { cpts_f.push_back(O * p + P); }
    map.drawOrbit(dl, cpts_f, col, thickness, /*closed=*/true, /*start=*/0);
}

// How far quiet rails sit from the canvas (see quietRgba); the live look on both
// map windows sets it (#17, #26, #D9).
static constexpr float kMinorQuiet = 0.090f;

// On-screen radius (px) at which a body's disc hides a name: below it a dot only
// blocks names that do not outrank it, above it blocks every name.
constexpr float kDiscBlocksNamesPx = 10.0f;

// Label priority, lower wins contested map patches: plan legs first, then focus,
// own craft, then catalogue by type (rocks last).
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

// Map text is collected and flushed after all lines -- inline text would be painted
// over by later bodies' rails. Names live in an arena copy because callers pass
// stack buffers; kMaxMapLabels caps the pile, dropping the least important first.
static constexpr size_t kMaxMapLabels = 160;
struct MapLabelPass {
    struct Item {
        MapLabelCand cand;
        ImU32 col;
        uint16_t off;             // into arena
    };
    std::vector<Item> items;
    std::vector<char> arena;
    // Non-candidate discs (above all the player's marker): names must not print
    // across them.
    std::vector<MapLabelCand> blocked;
    // Opaque body discs held back so orbit lines go under first: a body is solid and
    // nearer, so a rail painted over the sun reads as a gap in it. Queue order (star
    // -> planets -> moons, focus last) is the order they must land in.
    struct Disc { ImVec2 at; float r_px; ImU32 col; };
    std::vector<Disc> discs;

    void add(const ImVec2 &dot, float r_px, ImU32 col, const char *text,
             unsigned char prio) {
        const size_t len = std::strlen(text);
        // Item::off is uint16_t: drop the name rather than wrap into another's.
        if(arena.size() + len + 1 > 0xFFFFu) { return; }
        const uint16_t off = (uint16_t)arena.size();
        arena.insert(arena.end(), text, text + len + 1);
        items.push_back({{dot, ImGui::CalcTextSize(text), r_px, prio}, col, off});
    }
    // A non-candidate marker: names cross it only when they outrank `prio`
    // (tier 0 blocks every name). No default -- every call site says which.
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
        // kLabelTarget and above get the map's other side rather than vanishing off
        // its edge; lower tiers are dropped when their one slot does not fit.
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

// Legend glyphs: each is the shape drawUIMap actually draws for that kind, not a
// generic chip.
enum LegSwatch : unsigned char { kLegDot, kLegRing, kLegRingDot, kLegLine };
// 8 px across: the dot and ring glyph width (r = 4); see legendItemW.
static constexpr float kLegSwatchPx = 8.0f;
// Colours resolve by index from leg_col[] in drawUIMap. No entry for the faint
// asteroid/comet rails: their colour is a hair off the canvas, unreadable as a
// chip (#911).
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
static_assert(kMapLegendN == 8, "add the matching colour to leg_col in drawUIMap");

// imgui does NOT wrap a SameLine row -- it clips overflow -- so the map must
// reserve the legend's rows before drawing it.
static float legendItemW(const char *label) {
    // imgui puts ItemInnerSpacing between a label and its widget, not ItemSpacing;
    // legendRowsFor adds ItemSpacing.x between items.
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

// One visible body's map geometry, computed once per frame. Rails draw quiet-then-
// bright and discs/rings/names come after: pass order serves the eye, not the
// catalogue.
struct BodyRail {
    const std::vector<glm::dvec3> *pts;   // this body's orbit_caches entry (stable: map
                                          // nodes; the prune never runs mid-pass)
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

// Samples each rail's immutable epoch state (not the live rail -- that is what
// makes the cache hit). Labels go to `labels` for the caller to flush later.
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
        // The ellipse sits within apoapsis of the parent, so a miss on that disc
        // skips the body.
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
    /* Asteroid/comet rails are BACKGROUND: drawn first and a shade closer to the
       canvas -- same-width lines drawn last read as gaps in the planet's orbit, and
       near-parabolic comets otherwise needle across any map. */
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
        // Queued disc at the body's true radius (floored when zoomed out): all
        // catalogue rails are down by now, and a disc on top makes it look solid.
        labels.disc(r.body_px, r.body_r_px, ccol);
        // A dot blocks only lower-ranked names; a disc this wide is not a dot and
        // blocks every name (ink-on-grey is unreadable).
        if(r.body_r_px >= kDiscBlocksNamesPx) { labels.block(r.body_px, r.body_r_px, 0); }
        if(r.selected) {
            dl->AddCircle(r.body_px, r.body_r_px + 4.0f, ccol, 0, 1.0f);
        }
        // MapLabelPass picks the name's side and drops it if no slot fits the map.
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
    // A focus with no rail (star: no parent; SOI under 10 px: LOD-cut) would be the
    // only unlabelled thing on a map centred on it -- name it here.
    if(focus && focus->frame && !focus_rail) {
        labels.add(map.px(glm::dvec3(0.0, 0.0, 0.0)),
                   map.bodyRadiusPx(focus->radius, 4.0f),
                   ink, focus->name.c_str(), kLabelFocus);
    }
}

/* Stations a map should mark: the DRIVEN buildings (#872) the Surface Map refuses.
   Air platforms drift with the wind: no conic, marker and name only. The returned
   reference is valid only until the next call. */
struct MapStationMark {
    const StaticBuilding *b;
    glm::dvec3 pos;                            // the focus's frame, i.e. map space
    const std::vector<glm::dvec3> *conic;      // null for an air platform
    double peri_r = 0.0;                       // |conic[0]|, i.e. periapsis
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
            // Checked, not asserted: per-frame draw path with no NDEBUG build;
            // losing one ring beats aborting mid-pan.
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
        // One size gate for ring AND dot: at system zoom the 64 points smear a
        // hairline, and an ungated dot lands inside the focus disc with its name
        // dropped -- unexplained cyan specks.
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
    // Counted for --map-dump: what passed the size gate, NOT what fit the viewport
    // (pan and window size are the player's).
    g.map.station_marks = marked;
    g.map.station_marks_frame = ImGui::GetFrameCount();
    g.map.station_marks_focus = focus;
}

// Debris belts (JSON root "belts") as flat annuli, Tracking map only.
static const ImVec4 kBeltCols[] = {
    ImVec4(0.62f, 0.55f, 0.45f, 0.16f),
    ImVec4(0.55f, 0.63f, 0.75f, 0.12f),
};
constexpr size_t kBeltColsN = sizeof(kBeltCols) / sizeof(kBeltCols[0]);

// A FLAT ring in the star's equatorial plane: sample in world space and project --
// OrbitMap::drawRing draws a screen-space circle, correct only for spheres.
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
        // Quad list between the loops: imgui has no annulus primitive, and a stroke
        // would not foreshorten.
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

/* The focus frame's +X, passed to OrbitMap::setPlane as the screen-x reference: all three
   combo slots pin to it so switching the plane TILTS rather than rotates (#173, #185). */
static const glm::dvec3 kFocusEast(1.0, 0.0, 0.0);

/* The orbit map's plane for one combo slot: a normal in the focus's inertial frame plus the
   screen-x reference (zero length = OrbitMap derives the basis). Both maps and --map-dump go
   through here, so the slots, the picture and the numbers cannot drift apart (#173). */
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
    /* Screen-x pinned to the focus frame's +X in every slot (#185): unpinned, a focus far off
       the system plane pushed setPlane off its canonical branch and screen-east disagreed. A
       SCREEN choice, not the readout's zero longitude. */
    plane_x = kFocusEast;
}

/* AN/DN markers: rings, not dots -- the apside markers are dots on the same curve and must
   not read as one glyph. Hues in constants.h. */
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

/* Fit radius: the orbit's farthest reach -- apoapsis, or the current radius on an open conic
   -- floored at the body's radius. No-op unless the focus changed. */
static void fitMapView(MapState &m, TerrainBody &body, const ShipView *view,
                       bool force = false) {
    Vehicle *ship = view ? view->ship : nullptr;
    /* The elements must describe an orbit around the body being framed. NOT caught: a conic
       sampled before its own SOI re-home passes -- safe by phase, not by this check (#810). */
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
        // An open conic has no apoapsis; its reach is the current radius.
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

// The orbital map: right-clicking cycles its chrome (full window -> bare map -> no window).
void drawUIMap(Game &g) {
    // flightDrawUi draws the map AFTER the windows, and the Ship List is one: a switch
    // there leaves the conic describing the previous vessel.
    syncShipView(g);
    TransferPlanner &planner = g.xferPlanner;
    Vehicle *ship = simWorld().ship;
    std::vector<Vehicle *> &vehicles = simWorld().vehicles;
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

    // Mode 2 strips the chrome: the window is invisible but still hit-tested, so the map keeps
    // pan/zoom and the right-click cycle.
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
        // Without a ship the view describes a dead vessel: fit the body's disk (#810).
        fitMapView(g.map, *focus, ship ? &g.hud.view : nullptr);
        const float avail_w = ImGui::GetContentRegionAvail().x;
        const float avail_h = ImGui::GetContentRegionAvail().y;
        const float isp = ImGui::GetStyle().ItemSpacing.y;
        const float legend_h = std::max(16.0f, ImGui::GetTextLineHeight());
        // Controls above the map so they stay visible when the window is short. Legend rows
        // clipped to what the window can carry: map_h at 0 would leave ##mapnav dead.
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
        // A reference into the per-ship cache -- never a copy every frame.
        const std::vector<glm::dvec3> *traj_pts = nullptr;
        if(ship) {   // no ship, no conic: what the Tracking map has always done (#810)
            if(closed) {
                // Per-ship cache, trusted only while the ship is ON RAILS; off rails the
                // orbit is moving, so re-sample every frame. Fixed N: Surface Map shares it.
                const int N = 64;
                traj_pts = &orbit_caches[(const void *)ship].sample(
                    orbit_pos, orbit_vel, mu, N, ship->onRails);
            } else {
                // Open trajectory: an arc around periapsis, truncated at r_cap.
                const double r_cap = std::max<double>(
                    std::max(map_w, map_h) * (double)map_scale,
                    std::max(4.0 * o.periapsis_r, o.distance));
                const int N = 64;
                traj_pts = &orbit_caches[(const void *)ship].sampleOpen(
                    orbit_pos, orbit_vel, mu, N, r_cap);
            }
        }

        // Periapsis (both cases) and apoapsis (closed only): a closed orbit propagates exactly.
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

        // The map plane: a normal in the focus's inertial frame; OrbitMap derives an in-plane basis.
        // Without a ship the view's stale target normal must not leak into the basis.
        glm::dvec3 plane_n, plane_x;
        mapPlaneBasis(focus->frame, orbit_pos, orbit_vel, ship != nullptr, map_plane,
                      ship ? g.hud.view.target_h_hat : glm::dvec3(0.0), plane_n, plane_x);

        const ImVec4 bg = ImGui::GetStyle().Colors[ImGuiCol_WindowBg];
        const ImU32 ink       = contrastingColor(bg);
        const ImU32 col_ship  = ImGui::GetColorU32(ImVec4(0.20f, 0.80f, 0.40f, 1.0f));
        const ImU32 col_apsis = col_ship;  // periapsis / apoapsis: part of your orbit
        const ImU32 col_xfer  = ImGui::GetColorU32(ImVec4(0.35f, 0.55f, 1.00f, 1.0f));
        const ImU32 col_vessel = ImGui::GetColorU32(ImVec4(1.00f, 0.62f, 0.22f, 1.0f));
        const ImU32 col_child = ImGui::GetColorU32(ImVec4(0.55f, 0.55f, 0.55f, 1.0f));
        // Asteroid and comet rails: one offset off whichever canvas this window draws on.
        const ImU32 col_minor = ImGui::GetColorU32(quietRgba(bg, kMinorQuiet));
        const ImU32 col_body  = ink;
        const ImU32 col_sel   = ImGui::GetColorU32(ImVec4(0.90f, 0.90f, 0.90f, 1.0f));
        const ImU32 soi_col   = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.30f));
        // The near-body shell ring (science + surface-frame boundary), gray like the SOI.
        const ImU32 shell_col = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.35f));
        // Atmosphere top: a desaturated-blue disk behind the body; the rim marks where the air ends.
        const ImU32 col_atmo = ImGui::GetColorU32(ImVec4(0.35f, 0.50f, 0.66f, 0.20f));
        ImDrawList *dl = ImGui::GetWindowDrawList();

        if(map_mode == 0) {
            auto legend = [&](const char *label, ImU32 col, LegSwatch kind) {
                const ImVec2 p = ImGui::GetCursorScreenPos();
                const float half = kLegSwatchPx * 0.5f;
                // Centred on the row imgui will give this item, not on a literal: at
                // --font-size 26 and up a fixed 8 px centre rides above the word.
                const ImVec2 c(p.x + half, p.y + legend_h * 0.5f);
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
                // The label gets imgui's label gap, not the between-items gap.
                ImGui::SameLine(0.0f, ImGui::GetStyle().ItemInnerSpacing.x);
                // uiText, not TextUnformatted: the row is then in the --ui-list registry, so a case
                // can read "the legend is one line" off the rects (#885).
                uiText("%s", label);
            };
            const ImU32 leg_col[kMapLegendN] = {
                col_ship, col_vessel, ImGui::GetColorU32(kStationRgba),
                col_xfer, col_child, col_apsis,
                ImGui::GetColorU32(kColNodeAn), ImGui::GetColorU32(kColNodeDn)
            };
            // avail_w is GetContentRegionAvail() at this same cursor, so measure the row from here
            // -- the cursor starts at WindowPadding, not 0, and an un-normalised test wraps early.
            const float row_x0 = ImGui::GetCursorPosX();
            int drawn_rows = 1;
            for(size_t i = 0; i < kMapLegendN; i++) {
                // The live cursor, not an accumulator: imgui's own spacing is the truth, and it
                // already carries the SameLine gap that precedes this item.
                if(i && ImGui::GetCursorPosX() - row_x0
                          + legendItemW(kMapLegend[i].label) > avail_w) {
                    ImGui::NewLine();
                    ++drawn_rows;
                }
                legend(kMapLegend[i].label, leg_col[i], kMapLegend[i].kind);
                if(i + 1 < kMapLegendN) { ImGui::SameLine(); }
            }
            /* Two walks of one greedy fit: legendRowsFor reserves the rows, the live cursor draws
               them; if they part company the controls slide over the map (#885) -- the assert pins it. */
            assert(drawn_rows == want_rows);
            /* The fourth slot orients the map into the TARGET window's target orbit; picking it
               without a target is refused rather than silently re-orienting. The widget shows the
               plane the map is ACTUALLY in (RefPlane::mode), not the saved choice: a target that
               vanishes falls back to the ecliptic, and the choice itself survives. */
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

        // The TARGET window's selected body, highlighted on the map; nullptr for a ship target.
        TerrainBody *sel_body = nullptr;
        if(const auto *t = xferTarget()) { sel_body = t->body; }

        // SOI ring, faint; skipped when sub-pixel or far off-view (useless and expensive).
        auto draw_soi = [&](const glm::dvec3 &center, double soi_m, ImU32 col) {
            if(soi_m <= 0.0) { return; }
            const float r_px = (float)(soi_m / map_scale);
            if(r_px < 1.0f || r_px > 4000.0f) { return; }
            proj.drawRing(dl, center, soi_m, col, 1.0f);
        };

        /* Everything the map draws is clipped to the map rect: the legend and plane combo sit above
           it, and unclipped rails (a 400 AU comet needle reaches everywhere) painted over them. */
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
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->frame->soi, soi_col);
        // The near-body (rotating-frame) shell: drives the science orbit cut and surface-frame flip.
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->rot_frame->soi, shell_col);

        // top() is metres above MEAN SEA, so the disk starts at the datum (#406).
        const double atmo_top = focus->surface.atmosphere.top();
        if(atmo_top > 0.0) {
            proj.drawBody(dl, glm::dvec3(0.0, 0.0, 0.0),
                         focus->seaLevelRadius() + atmo_top, col_atmo, 3.0f);
        }
        // closed=true for the ellipse; false for the open arc (a chord would close it).
        if(traj_pts) { proj.drawOrbit(dl, *traj_pts, col_ship, 1.0f, closed); }
        const float focus_r_px = proj.bodyRadiusPx(focus->radius, 3.0f);
        labels.disc(focus_px, focus_r_px, col_body);
        // Tier 0: the focus is drawn in ink, so a name across it is ink on ink.
        labels.block(focus_px, focus_r_px, 0);
        // Lines end here: every body disc lands as one solid layer, so later markers stay legible.
        labels.flushDiscs(dl);
        // Ship marker + the other ships of this body: both read the ship's state, so
        // the whole pair stays off when there is no ship, as the Tracking copy does (#810).
        if(ship) {
            const ImVec2 ship_px = proj.px(orbit_pos);
            dl->AddLine(focus_px, ship_px, ink, 1.0f);
            dl->AddCircleFilled(ship_px, 5.0f, ink);
            dl->AddCircle(ship_px, 8.0f, col_ship, 0, 1.5f);
            // The ship's name is the one name it keeps: the orbiting body sits under it at any zoom.
            labels.block(ship_px, 9.0f, kLabelShip);
            proj.drawArrow(dl, orbit_pos, orbit_vel, 24.0f, col_ship, 1.5f);
            // Apside markers only mean anything for a non-circular orbit.
            if(o.ecc > 1e-3) {
                if(have_peri) { proj.drawDot(dl, peri_p, 4.0f, col_apsis); }
                if(have_apo)  { proj.drawDot(dl, apo_p,  4.0f, col_apsis); }
            }
            drawMapNodes(proj, dl, o, mu);

            // Every other ship in this body: its orbit (when closed) plus a dot + label. An escaping
            // ship has no closed orbit -- sample() returns empty -- so only its marker shows.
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

        // Stations around this body: an orbital platform's conic plus a marker, an air platform
        // a marker only (#872).
        drawMapStations(g, focus, proj, dl, view, map_scale, labels);

        /* Paired on IDENTITY, not index: xfer.target is the identity the solve was computed for,
           so clicking "none" stops the pair matching in the same frame (index pairing read
           xferTargets[-1], #392). And xfer.subject: a subject mismatch is one hull's place along
           another's burn (#809). */
        if(xfer.valid && xfer.target == planner.xfer_sel && xfer.subject == simWorld().ship) {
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

        // Names last: every line is down by now, so no rail, SOI ring or transfer leg can cross a name.
        labels.flush(dl, view, focus_px);
        dl->PopClipRect();
    });
}

// ---- Tracking Station windows --------------------------------------------
// Copies of the flight Ship List and Orbital Map, each renamed to its own window id so
// the Tracking versions can diverge.

void drawTrackingShipList(Game &g) {
    Vehicle *ship = simWorld().ship;
    std::vector<Vehicle *> &vehicles = simWorld().vehicles;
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
    Vehicle *ship = simWorld().ship;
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

        // Without a ship the view's stale target normal must not leak into the basis.
        glm::dvec3 plane_n, plane_x;
        mapPlaneBasis(focus->frame, orbit_pos, orbit_vel, ship != nullptr,
                      map_plane, ship ? g.hud.view.target_h_hat : glm::dvec3(0.0),
                      plane_n, plane_x);

        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const float center_x = p0.x + mapW * 0.5f;
        const float center_y = p0.y + mapH * 0.5f;

        ImGui::InvisibleButton("##mapnav", ImVec2(mapW, mapH));
        const bool over_map = ImGui::IsItemHovered();
        const ImGuiIO &g_io = ImGui::GetIO();
        if(over_map && g_io.MouseWheel != 0.0f) {
            // Wheel UP zooms IN; scale is m/px, so it goes DOWN.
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
        const ImU32 col_apsis = col_ship;
        const ImU32 col_vessel = ImGui::GetColorU32(ImVec4(1.00f, 0.62f, 0.22f, 1.0f));
        const ImU32 col_child = ImGui::GetColorU32(ImVec4(0.55f, 0.55f, 0.55f, 1.0f));
        const ImU32 col_minor = ImGui::GetColorU32(quietRgba(bg, kMinorQuiet));
        const ImU32 col_body  = ink;
        const ImU32 col_sel   = ImGui::GetColorU32(ImVec4(0.90f, 0.90f, 0.90f, 1.0f));
        const ImU32 soi_col   = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.30f));
        // The near-body shell ring: science + surface-frame boundary.
        const ImU32 shell_col = ImGui::GetColorU32(ImVec4(0.50f, 0.50f, 0.50f, 0.35f));
        const ImU32 col_atmo = ImGui::GetColorU32(ImVec4(0.35f, 0.50f, 0.66f, 0.20f));
        ImDrawList *dl = ImGui::GetWindowDrawList();
        const ImVec2 focus_px = proj.px(glm::dvec3(0.0, 0.0, 0.0));

        TerrainBody *sel_body = nullptr;
        if(const auto *t = xferTarget()) { sel_body = t->body; }

        auto draw_soi = [&](const glm::dvec3 &center, double soi_m, ImU32 col) {
            if(soi_m <= 0.0) { return; }
            const float r_px = (float)(soi_m / map_scale);
            if(r_px < 1.0f || r_px > 4000.0f) { return; }
            proj.drawRing(dl, center, soi_m, col, 1.0f);
        };

        // Clipped and label-deferred exactly as the flight map, for identical behaviour.
        static thread_local MapLabelPass labels;
        labels.reset();
        const MapViewRect view{p0.x, p0.y, p0.x + mapW, p0.y + mapH};
        dl->PushClipRect(p0, ImVec2(p0.x + mapW, p0.y + mapH), true);
        // Belts go down first: orbits and bodies read through them, names come last.
        drawDebrisBelts(g, focus, proj, dl, view, map_scale);
        drawSystemBodyOrbits(g, focus, proj, dl, view, map_scale,
                             sel_body, col_child, col_minor, col_sel, ink,
                             soi_col, labels);
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->frame->soi, soi_col);
        draw_soi(glm::dvec3(0.0, 0.0, 0.0), focus->rot_frame->soi, shell_col);

        // top() is metres above MEAN SEA, so the disk starts at the datum (#406).
        const double atmo_top = focus->surface.atmosphere.top();
        if(atmo_top > 0.0) {
            proj.drawBody(dl, glm::dvec3(0.0, 0.0, 0.0),
                         focus->seaLevelRadius() + atmo_top, col_atmo, 3.0f);
        }
        // The conic is a line: under the body discs, exactly as on the flight map.
        if(ship) { proj.drawOrbit(dl, *traj_pts, col_ship, 1.0f, closed); }
        const float focus_r_px = proj.bodyRadiusPx(focus->radius, 3.0f);
        labels.disc(focus_px, focus_r_px, col_body);
        // The focus is drawn in ink, so a name across it would be ink on ink.
        labels.block(focus_px, focus_r_px, 0);
        // Every body disc lands as one solid layer under the markers and names.
        labels.flushDiscs(dl);

        if(ship) {
            const ImVec2 ship_px = proj.px(orbit_pos);
            dl->AddLine(focus_px, ship_px, ink, 1.0f);
            dl->AddCircleFilled(ship_px, 5.0f, ink);
            dl->AddCircle(ship_px, 8.0f, col_ship, 0, 1.5f);
            labels.block(ship_px, 9.0f, kLabelShip);
            proj.drawArrow(dl, orbit_pos, orbit_vel, 24.0f, col_ship, 1.5f);
            // Apside markers only mean anything for a non-circular orbit.
            if(o.ecc > 1e-3) {
                if(have_peri) { proj.drawDot(dl, peri_p, 4.0f, col_apsis); }
                if(have_apo)  { proj.drawDot(dl, apo_p,  4.0f, col_apsis); }
            }
            drawMapNodes (proj, dl, o, mu);

            // Every ship, any SOI: a conic around its OWN central body, projected
            // here; escaping ships get the marker only (their sample comes back empty).
            for(auto *s : simWorld().vehicles) {
                if(s == ship || !s->frame) { continue; }
                Frame *inertial = s->frame->getNonRotFrame();
                const double mu_c = inertial ? inertial->body->mu : 0.0;
                if(!inertial || mu_c <= 0.0) { continue; }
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

        // Stations drawn with or without a ship: the Tracking Station is where
        // players look for one to visit (#872).
        drawMapStations(g, focus, proj, dl, view, map_scale, labels);

        labels.flush(dl, view, focus_px);
        dl->PopClipRect();

        if(!ship) {
            ImGui::Text("No ships yet -- launch one from the VAB.");
        }

    });
    ImGui::PopStyleColor();
    ImGui::PopStyleVar(2);
}

/* The #872 half of --map-dump: what the map windows mark and whether one marked it
   THIS frame. Rows carry pos AND the placement anchor: on a circular orbit a radius
   check cannot tell a live marker from one frozen at placement. */
static void dumpMapStations(Game &g, TerrainBody *focus) {
    /* drawn=-1 says no window marked these this frame -- sim time cannot answer,
       because acceleration burns sim per frame. */
    const bool fresh = g.map.station_marks_frame == ImGui::GetFrameCount()
                    && g.map.station_marks_focus == focus;
    const int drawn = fresh ? g.map.station_marks : -1;
    for(const MapStationMark &s : collectMapStations(focus)) {
        /* An orbital building's epoch state IS its placement anchor and never moves,
           so printing it next to pos says whether the mark rides the driven pose. An
           air platform has no anchor: "none", not (0,0,0). */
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
               simWorld().time, focus->name.c_str(), s.b->id.c_str(),
               s.b->orbital ? "orbit" : "air",       // the collector admits only these
               glm::length(s.pos),
               s.conic ? s.conic->size() : (size_t)0, s.peri_r, s.gate_r,
               s.pos.x, s.pos.y, s.pos.z, anc, drawn);
    }
}

/* --map-dump MS: the basis each map plane slot produces. The map is pure drawing, so
   a flipped e2 is invisible to every check but an eyeball (#181). */
void dumpMapBasis(Game &g) {
    Vehicle *ship = simWorld().ship;
    dumpMapStations(g, ship ? ship->m_parent : g.home);
    if(!ship || !ship->m_parent || !ship->m_parent->frame) {
        // A silent no-op would read as "the map has no basis to report".
        printf("[mapdump] no active ship, nothing to dump\n");
        fflush(stdout);
        return;
    }
    Frame *focus_frame = ship->m_parent->frame;
    /* The tgt slot exists only while a transfer target is picked: printing the
       ecliptic fallback under it would be the lie uiRefPlane refuses. */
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
        /* A prograde body at +e1 moves along n x e1, which must read -e2 on screen
           in every slot (#181); +1 here means that slot sweeps the other way. */
        const double sweep = glm::dot(glm::cross(m.n, m.e1), m.e2);
        /* AN/DN markers per slot; "-" when the slot has no crossing -- the Orbital
           slot always, since an orbit does not cross its own plane. */
        glm::dvec3 an(0.0), dn(0.0);
        const int nodes = orbitNodePoints(g.hud.view.o, m.n, g.hud.view.mu, an, dn);
        char an_s[64] = "-", dn_s[64] = "-";
        if(nodes & kNodeAn) {
            snprintf(an_s, sizeof an_s, "(%.0f,%.0f,%.0f)", an.x, an.y, an.z);
        }
        if(nodes & kNodeDn) {
            snprintf(dn_s, sizeof dn_s, "(%.0f,%.0f,%.0f)", dn.x, dn.y, dn.z);
        }
        // Sim time, like [orbitlog]/[orbinfo], so a t= filter means the same instant.
        printf("[mapdump] t=%.1fs slot=%s n=(%.6f,%.6f,%.6f) e1=(%.6f,%.6f,%.6f) "
               "e2=(%.6f,%.6f,%.6f) sweep=%+d an=%s dn=%s\n",
               simWorld().time, refPlaneName(slot),
               m.n.x, m.n.y, m.n.z, m.e1.x, m.e1.y, m.e1.z,
               m.e2.x, m.e2.y, m.e2.z, sweep > 0.0 ? 1 : -1, an_s, dn_s);
    }
    fflush(stdout);
}

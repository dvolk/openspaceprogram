#pragma once
// orbitmap.h -- orthographic top-down map; drops the out-of-plane component.

#include <algorithm>
#include <cassert>
#include <cmath>

#include <glm/glm.hpp>

#include <vector>

#include <imgui.h>

struct OrbitMap {
    double cx = 200.0, cy = 200.0;  // focus, screen px
    double scale = 6000.0;          // m per px
    // Map plane in the focus frame; default is the rail plane.
    glm::dvec3 n  = glm::dvec3(0.0, 1.0, 0.0);
    glm::dvec3 e1 = glm::dvec3(1.0, 0.0, 0.0);
    glm::dvec3 e2 = glm::dvec3(0.0, 0.0, 1.0);

    // x_axis pins screen-x in-plane (zero -> node line), so a plane flip tilts
    // rather than rotates (#173). e1 x e2 = -n on every path: prograde CCW (#181).
    void setPlane(const glm::dvec3 &normal,
                  const glm::dvec3 &x_axis = glm::dvec3(0.0)) {
        n = glm::normalize(normal);
        const glm::dvec3 t = x_axis - glm::dot(x_axis, n) * n;  // in-plane part
        // t == 0 (collinear, incl. the zero default) -> normalize would NaN.
        if(glm::length(t) > 1e-9) {
            e1 = glm::normalize(t);
            e2 = glm::cross(e1, n);
            return;
        }
        if(glm::abs(glm::dot(n, glm::dvec3(0.0, 1.0, 0.0))) > 0.99) {
            // Derived basis degenerates; fixed basis, e2's sign keeps e1 x e2 = -n.
            e1 = glm::dvec3(1.0, 0.0, 0.0);
            e2 = n.y < 0.0 ? glm::dvec3(0.0, 0.0, -1.0)
                           : glm::dvec3(0.0, 0.0, 1.0);
        } else {
            // Node line with the rail plane.
            e1 = glm::normalize(glm::cross(glm::dvec3(0.0, 1.0, 0.0), n));
            e2 = glm::cross(e1, n);
        }
    }

    glm::dvec2 project(const glm::dvec3 &p) const {
        return glm::dvec2(cx + glm::dot(p, e1) / scale,
                          cy + glm::dot(p, e2) / scale);
    }

    ImVec2 px(const glm::dvec3 &p) const {
        const glm::dvec2 q = project(p);
        return ImVec2(float(q.x), float(q.y));
    }

    // start rotates the point order to begin/end at a marker.
    void drawOrbit(ImDrawList *dl, const std::vector<glm::dvec3> &pts,
                   ImU32 col, float thickness = 1.0f, bool closed = true,
                   size_t start = 0) const {
        const size_t n = pts.size();
        if(n < 2) { return; }
        // Reused: per-call vectors were measurable allocator traffic.
        thread_local std::vector<ImVec2> sp;
        sp.clear();
        sp.reserve(n);
        for(size_t j = 0; j < n; j++) { sp.push_back(px(pts[(start + j) % n])); }
        const ImDrawFlags flags =
            closed ? ImDrawFlags_Closed : ImDrawFlags_None;
        dl->AddPolyline(sp.data(), (int)sp.size(), col, thickness, flags);
    }

    void drawDot(ImDrawList *dl, const glm::dvec3 &p, float r_px,
                 ImU32 col) const {
        dl->AddCircleFilled(px(p), r_px, col);
    }

    // Floored so a body stays visible when zoomed out to sub-pixel.
    float bodyRadiusPx(double radius_m, float min_px) const {
        return fmaxf(min_px, (float)(radius_m / scale));
    }

    void drawBody(ImDrawList *dl, const glm::dvec3 &pos, double radius_m,
                  ImU32 col, float min_px = 0.0f) const {
        dl->AddCircleFilled(px(pos), bodyRadiusPx(radius_m, min_px), col);
    }

    void drawRing(ImDrawList *dl, const glm::dvec3 &center, double radius_m,
                  ImU32 col, float thickness = 1.0f) const {
        dl->AddCircle(px(center), float(radius_m / scale), col, 0, thickness);
    }

    // Fixed-pixel arrow; nothing drawn if the direction is purely out of plane.
    void drawArrow(ImDrawList *dl, const glm::dvec3 &origin,
                   const glm::dvec3 &dir, float len_px, ImU32 col,
                   float thickness = 1.5f) const {
        const glm::dvec3 dp = dir - glm::dot(dir, n) * n;
        const double dl_len = glm::length(dp);
        if(dl_len < 1e-9) { return; }
        const glm::dvec2 d2(glm::dot(dp, e1) / dl_len,
                            glm::dot(dp, e2) / dl_len);
        const ImVec2 from = px(origin);
        const ImVec2 to(from.x + d2.x * len_px, from.y + d2.y * len_px);
        dl->AddLine(from, to, col, thickness);
        const float ah = 6.0f;                       // arrowhead size (px)
        const float a  = atan2f(d2.y, d2.x);
        dl->AddLine(to, ImVec2(to.x - ah * cosf(a + 0.5f),
                               to.y - ah * sinf(a + 0.5f)), col, thickness);
        dl->AddLine(to, ImVec2(to.x - ah * cosf(a - 0.5f),
                               to.y - ah * sinf(a - 0.5f)), col, thickness);
    }
};

// Near-black or near-white, whichever contrasts with bg (Rec. 709, 0.5).
inline ImU32 contrastingColor(const ImVec4 &bg,
                              const ImVec4 &dark  = ImVec4(0.08f, 0.08f, 0.08f, 1.0f),
                              const ImVec4 &light = ImVec4(0.95f, 0.95f, 0.95f, 1.0f)) {
    const float lum = 0.2126f * bg.x + 0.7152f * bg.y + 0.0722f * bg.z;
    const ImVec4 c = (lum > 0.5f) ? dark : light;
    // Packed by hand to stay usable in the link-free unit test.
    const int r = (int)(c.x * 255.0f + 0.5f);
    const int g = (int)(c.y * 255.0f + 0.5f);
    const int b = (int)(c.z * 255.0f + 0.5f);
    const int a = (int)(c.w * 255.0f + 0.5f);
    return (ImU32)(((a & 0xFF) << 24) | ((b & 0xFF) << 16) |
                   ((g & 0xFF) << 8) | (r & 0xFF));
}

// Gray v away from the canvas, so a quiet rail stays quiet on either theme.
// Returns ImVec4; the caller's GetColorU32 applies style.Alpha.
inline ImVec4 quietRgba(const ImVec4 &bg, float v) {
    assert(v >= 0.0f);
    const float lum = 0.2126f * bg.x + 0.7152f * bg.y + 0.0722f * bg.z;
    const float d = (lum > 0.5f) ? -v : v;
    const auto ch = [d](float c) {
        const float x = c + d;
        return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
    };
    return ImVec4(ch(bg.x), ch(bg.y), ch(bg.z), 1.0f);
}

// --- Map names ------------------------------------------------------------------
// A name waiting to be placed; the caller measures the text (no font here).
struct MapLabelCand {
    ImVec2 dot;       // the marker the name belongs to
    ImVec2 size;      // text extent
    float r_px;       // that marker's radius, for the air gap
    unsigned char prio;   // lower claims space first
};
struct MapLabelPlaced { int cand; ImVec2 at; };   // index into items; top-left to draw at

// must_fit_tier with no backup slot; real tiers are 0..10 in gameui_map.cpp.
constexpr unsigned char kMapLabelNoBackup = 255;

// Slots: right, left, below, above. Vertical ones clear the horizontal row, not
// just the marker, or they land on the side name.
inline void mapLabelSlots(const MapLabelCand &c, float pad, ImVec2 out[4]) {
    const float g = c.r_px + pad;
    out[0] = ImVec2(c.dot.x + g,              c.dot.y - c.size.y * 0.5f);
    out[1] = ImVec2(c.dot.x - g - c.size.x,   c.dot.y - c.size.y * 0.5f);
    out[2] = ImVec2(c.dot.x - c.size.x * 0.5f, c.dot.y + g + c.size.y * 0.5f);
    out[3] = ImVec2(c.dot.x - c.size.x * 0.5f, c.dot.y - g - c.size.y * 1.5f);
}

// Outward side along the dominant axis. Depends only on (marker - focus), which
// pan and zoom preserve, so a name that does not fit is dropped, not moved (#808).
inline int mapLabelSlot(const MapLabelCand &c, const ImVec2 &focus) {
    const float dx = c.dot.x - focus.x;
    const float dy = c.dot.y - focus.y;   // screen y grows DOWN
    if(std::fabs(dx) >= std::fabs(dy)) { return dx >= 0.0f ? 0 : 1; }  // right / left
    return dy >= 0.0f ? 2 : 3;           // below / above
}

// The near-side slot of the same axis.
inline int mapLabelOpposite(int slot) { return slot ^ 1; }   // right<->left, below<->above

// Claims space in priority order; the rest are dropped, never slid off their
// marker. The grid bounds overlap tests to the cells a box touches.
class LabelGrid {
public:
    void reset(const ImVec4 &view, float cell) {
        x0_ = view.x; y0_ = view.y; cell_ = cell;
        cols_ = (int)((view.z - view.x) / cell) + 2;
        rows_ = (int)((view.w - view.y) / cell) + 2;
        heads_.assign((size_t)cols_ * rows_, -1);
        nodes_.clear();
    }
    // Another NAME always blocks; a MARKER blocks only names no more important
    // than itself, so a 1 px moon dot cannot veto "Earth".
    bool freeBox(const ImVec4 &b, unsigned char prio) const {
        const int cx0 = clampCol(b.x), cx1 = clampCol(b.z);
        const int cy0 = clampRow(b.y), cy1 = clampRow(b.w);
        for(int cy = cy0; cy <= cy1; cy++) {
            for(int cx = cx0; cx <= cx1; cx++) {
                for(int i = heads_[(size_t)cy * cols_ + cx]; i >= 0; i = nodes_[i].next) {
                    const Node &n = nodes_[i];
                    const ImVec4 &t = n.box;
                    if(!(b.z > t.x && b.x < t.z && b.w > t.y && b.y < t.w)) { continue; }
                    if(!n.disc || n.prio <= prio) { return false; }
                }
            }
        }
        return true;
    }
    void claimName(const ImVec4 &b) { claim(b, 0, false); }
    void claimDisc(const ImVec4 &b, unsigned char prio) { claim(b, prio, true); }
    void claim(const ImVec4 &b, unsigned char prio, bool disc) {
        // Fully off the map: nothing drawable overlaps it. A partly off box is
        // clamped, which keeps an edge marker's dot free of names.
        if(b.z < x0_ || b.x > x0_ + (float)cols_ * cell_ ||
           b.w < y0_ || b.y > y0_ + (float)rows_ * cell_) { return; }
        const int cx0 = clampCol(b.x), cx1 = clampCol(b.z);
        const int cy0 = clampRow(b.y), cy1 = clampRow(b.w);
        for(int cy = cy0; cy <= cy1; cy++) {
            for(int cx = cx0; cx <= cx1; cx++) {
                const size_t h = (size_t)cy * cols_ + cx;
                nodes_.push_back({ b, heads_[h], prio, disc });
                heads_[h] = (int)nodes_.size() - 1;
            }
        }
    }
private:
    struct Node { ImVec4 box; int next; unsigned char prio; bool disc; };
    int clampCol(float x) const {
        const int c = (int)((x - x0_) / cell_);
        return c < 0 ? 0 : (c >= cols_ ? cols_ - 1 : c);
    }
    int clampRow(float y) const {
        const int r = (int)((y - y0_) / cell_);
        return r < 0 ? 0 : (r >= rows_ ? rows_ - 1 : r);
    }
    int cols_ = 0, rows_ = 0;
    float x0_ = 0.0f, y0_ = 0.0f, cell_ = 1.0f;
    std::vector<int> heads_;      // cell -> first node index, -1 when empty
    std::vector<Node> nodes_;     // one node per (box, cell) pair
};

// must_fit_tier: at or below that priority a clipped name takes the opposite
// side; 255 -> pure drop. `out` is filled, not returned, so callers reuse it.
template <class Item>
inline void placeMapLabelsInto(std::vector<MapLabelPlaced> &out,
                               const std::vector<Item> &items,
                               const std::vector<MapLabelCand> &blocks,
                               const ImVec4 &view,
                               const ImVec2 &focus,
                               size_t max_drawn,
                               float gap = 1.0f, float pad = 4.0f,
                               float cell = 32.0f,
                               unsigned char must_fit_tier = 255) {
    // Counting a fixed tier ladder beats sorting: no per-frame allocation, and
    // catalogue order is kept within a tier.
    static thread_local std::vector<int> order;
    unsigned counts[256] = {};
    for(const Item &it : items) { counts[(unsigned char)it.cand.prio]++; }
    unsigned at[256];
    unsigned run = 0;
    for(int t = 0; t < 256; t++) { at[t] = run; run += counts[t]; }
    order.clear();
    order.resize(items.size());
    for(size_t i = 0; i < items.size(); i++) {
        order[at[(unsigned char)items[i].cand.prio]++] = (int)i;
    }

    // Shared across frames and both map windows; reset() re-fits it.
    static thread_local LabelGrid grid;
    grid.reset(view, cell);
    // Markers first so a body keeps its dot even when its name does not fit.
    for(const Item &it : items) {
        const MapLabelCand &c = it.cand;
        grid.claimDisc(ImVec4(c.dot.x - c.r_px - gap, c.dot.y - c.r_px - gap,
                              c.dot.x + c.r_px + gap, c.dot.y + c.r_px + gap), c.prio);
    }
    for(const MapLabelCand &b : blocks) {
        grid.claimDisc(ImVec4(b.dot.x - b.r_px - gap, b.dot.y - b.r_px - gap,
                              b.dot.x + b.r_px + gap, b.dot.y + b.r_px + gap), b.prio);
    }

    out.clear();
    out.reserve(max_drawn < items.size() ? max_drawn : items.size());
    ImVec2 slot[4];
    for(int idx : order) {
        if(out.size() >= max_drawn) { break; }
        const MapLabelCand &c = items[(size_t)idx].cand;
        mapLabelSlots(c, pad, slot);
        int chosen = mapLabelSlot(c, focus);
        // Negated so a NaN marker fails too, or a name prints at NaN.
        ImVec4 box(slot[chosen].x - gap, slot[chosen].y - gap,
                   slot[chosen].x + c.size.x + gap,
                   slot[chosen].y + c.size.y + gap);
        const bool fits = (box.x >= view.x && box.z <= view.z &&
                           box.y >= view.y && box.w <= view.w);
        if(!fits && must_fit_tier != kMapLabelNoBackup && c.prio <= must_fit_tier) {
            // The one allowed move: a name the player needs, within a width of
            // the border -- not mid-map, where flips were distracting (#813).
            chosen = mapLabelOpposite(chosen);
            box = ImVec4(slot[chosen].x - gap, slot[chosen].y - gap,
                         slot[chosen].x + c.size.x + gap,
                         slot[chosen].y + c.size.y + gap);
            if(!(box.x >= view.x && box.z <= view.z &&
                 box.y >= view.y && box.w <= view.w)) { continue; }
        } else if(!fits) {
            continue;
        }
        if(!grid.freeBox(box, c.prio)) { continue; }
        grid.claimName(box);
        out.push_back({idx, slot[chosen]});
    }
}

// By-value shape for fixtures; keep its parameters in sync with the above.
template <class Item>
inline std::vector<MapLabelPlaced> placeMapLabels(const std::vector<Item> &items,
                                                  const std::vector<MapLabelCand> &blocks,
                                                  const ImVec4 &view,
                                                  const ImVec2 &focus,
                                                  size_t max_drawn,
                                                  float gap = 1.0f, float pad = 4.0f,
                                                  float cell = 32.0f,
                                                  unsigned char must_fit_tier = 255) {
    std::vector<MapLabelPlaced> out;
    placeMapLabelsInto(out, items, blocks, view, focus, max_drawn,
                       gap, pad, cell, must_fit_tier);
    return out;
}

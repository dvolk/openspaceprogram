// ui.h -- the imgui window wrapper: slot layout, size, reset.

#pragma once

#include <imgui.h>
#include <imgui_internal.h> // ImGuiWindow, FindWindowByName

#include <cassert>
#include <cstddef>
#include <float.h>
#include <string>
#include <unordered_map>

namespace ui {

// Request a full UI reset; consumed by the next Window() call of the frame.
inline bool& ResetFlag() { static bool f = false; return f; }
inline void  ResetGui() { ResetFlag() = true; }

enum class Slot {
    TopLeft, TopCenter, TopRight,
    MiddleLeft, Center, MiddleRight,
    BottomLeft, BottomCenter, BottomRight,
};

struct Options {
    Slot slot = Slot::Center;            // where to place the window
    ImVec2 offset = ImVec2(0.0f, 0.0f);  // pixel nudge from the slot anchor

    // The source must be drawn earlier in the frame; if closed, the slot placement stands.
    const char* left_of = nullptr;
    const char* right_of = nullptr;
    const char* below = nullptr;

    // Initial size on layout; (-1, -1) = fit to content.
    ImVec2 initial_size = ImVec2(-1.0f, -1.0f);

    // Fit the frame to content EVERY frame, clamped to this ceiling. A bounded
    // initial_size leaves a dead half that swallows clicks (#1395).
    ImVec2 max_size = ImVec2(-1.0f, -1.0f);

    // Fixed width in font-size units (tracks font/DPI); height auto-fits.
    float fixed_width = -1.0f;

    ImGuiSizeCallback size_cb = nullptr;
    void *size_cb_data = nullptr;

    bool fixed = false;      // no move, no resize; re-placed every frame
    bool closable = false;   // show the X close button (the menu windows)
    bool default_open = true; // open state a reset restores
    /* A summoned window appears Center whatever its slot; false keeps the
       authored slot so an every-scene panel (F1) does not land on the root
       menu's rows (#1434). */
    bool open_centered = true;

    ImGuiWindowFlags flags = 0; // extra raw imgui flags (e.g. NoTitleBar)
};

class Manager {
public:
    struct WinState {
        bool open = true;
        bool default_open = true;
        bool fixed = false;          // from options: re-laid-out every frame
        int applied_generation = 0; // layout applied for this generation?
        /* A scene may re-slot a window (#1435) without bumping the generation,
           so track the applied slot or it keeps the old one forever. */
        Slot applied_slot = Slot::Center;
        int wait_frames = 0;        // frames spent waiting for a source rect
        int layout_frame = 0;       // imgui frame of the last relayout
        bool has_rect = false;      // measured on screen rect, this frame
        int first_rect_frame = -1;  // imgui frame of the first measured rect
        ImVec2 rect_min, rect_max;
    };

    static Manager& Get() { static Manager m; return m; }

    ImVec2 margin = ImVec2(8.0f, 8.0f); // slot distance from viewport edges
    float spacing = 8.0f;               // gap used by left_of / right_of / below
    int max_wait = 8;                   // frames to wait for a late source
    int generation = 1;
    /* initial_size is authored in reference-DPI pixels while the rows scale with
       "Apply DPI"; Game::apply_ui_style sets this next to ScaleAllSizes. */
    float seed_scale = 1.0f;

    WinState& state(const char* name, const Options& o) {
        auto it = states.find(name);
        if (it == states.end()) {
            WinState st;
            st.open = st.default_open = o.default_open;
            st.fixed = o.fixed;
            it = states.emplace(name, st).first;
        }
        it->second.default_open = o.default_open;
        it->second.fixed = o.fixed;
        return it->second;
    }

    WinState* find(const char* name) {
        auto it = states.find(name);
        return it == states.end() ? nullptr : &it->second;
    }

    // Does not touch default_open (state() would overwrite it).
    void set_open(const char* name, bool open) {
        auto it = states.find(name);
        if (it == states.end()) {
            WinState st;
            st.open = open;
            it = states.emplace(name, st).first;
        }
        it->second.open = open;
    }

    void reset_now() {
        generation++;
        for (auto& kv : states) {
            WinState& st = kv.second;
            st.open = st.default_open;
            st.applied_generation = 0;
            st.wait_frames = 0;
            st.has_rect = false;
            st.first_rect_frame = -1;
        }
        ResetFlag() = false;
    }

    void sync_frame() {
        if (ResetFlag())
            reset_now();
    }

    // Record the on-screen rect after End(), for later windows' left_of / right_of / below.
    void cache_rect(const char* name) {
        WinState* st = find(name);
        if (st == nullptr)
            return;
        ImGuiWindow* w = ImGui::FindWindowByName(name);
        if (w == nullptr)
            return;
        st->rect_min = w->Pos;
        st->rect_max = ImVec2(w->Pos.x + w->Size.x, w->Pos.y + w->Size.y);
        st->has_rect = true;
        if (st->first_rect_frame < 0)
            st->first_rect_frame = (int)ImGui::GetFrameCount();
    }

    static void slot_anchor(Slot slot, const ImVec2& m,
                            ImVec2& pos, ImVec2& pivot) {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImVec2 min(vp->WorkPos.x + m.x, vp->WorkPos.y + m.y);
        ImVec2 max(vp->WorkPos.x + vp->WorkSize.x - m.x,
                   vp->WorkPos.y + vp->WorkSize.y - m.y);
        if (max.x < min.x) max.x = min.x;
        if (max.y < min.y) max.y = min.y;
        ImVec2 cx(vp->WorkPos.x + vp->WorkSize.x * 0.5f,
                  vp->WorkPos.y + vp->WorkSize.y * 0.5f);

        switch (slot) {
        case Slot::TopLeft:      pos = min;                    pivot = ImVec2(0.0f, 0.0f); break;
        case Slot::TopCenter:    pos = ImVec2(cx.x, min.y);    pivot = ImVec2(0.5f, 0.0f); break;
        case Slot::TopRight:     pos = ImVec2(max.x, min.y);   pivot = ImVec2(1.0f, 0.0f); break;
        case Slot::MiddleLeft:   pos = ImVec2(min.x, cx.y); pivot = ImVec2(0.0f, 0.5f); break;
        case Slot::Center:       pos = cx;   pivot = ImVec2(0.5f, 0.5f); break;
        case Slot::MiddleRight:  pos = ImVec2(max.x, cx.y); pivot = ImVec2(1.0f, 0.5f); break;
        case Slot::BottomLeft:   pos = ImVec2(min.x, max.y); pivot = ImVec2(0.0f, 1.0f); break;
        case Slot::BottomCenter: pos = ImVec2(cx.x, max.y); pivot = ImVec2(0.5f, 1.0f); break;
        case Slot::BottomRight:  pos = max;  pivot = ImVec2(1.0f, 1.0f); break;
        }
    }

    // False while waiting for a source rect; after max_wait frames the slot placement stands.
    bool resolve(const Options& o, WinState& self,
                 ImVec2& pos, ImVec2& pivot) {
        slot_anchor(o.slot, margin, pos, pivot);
        pos.x += o.offset.x;
        pos.y += o.offset.y;
        if (o.left_of != nullptr && !axis_from(o.left_of, self, true, true, pos, pivot))
            return false;
        if (o.right_of != nullptr && !axis_from(o.right_of, self, true, false, pos, pivot))
            return false;
        if (o.below != nullptr && !axis_from(o.below, self, false, false, pos, pivot))
            return false;
        return true;
    }

private:
    bool axis_from(const char* src, WinState& self, bool x_axis, bool left,
                   ImVec2& pos, ImVec2& pivot) {
        const WinState* s = find(src);
        if (s == nullptr || !s->open)
            return true; // source closed or unknown: slot placement stands
        if (!s->has_rect) {
            if (++self.wait_frames < max_wait)
                return false; // source declared later this frame: wait
            return true;      // it never showed up: slot placement stands
        }
        // imgui applies a content-fit size only on the NEXT frame's Begin, so a first-appearance
        // rect is not yet real. Wait one frame.
        if (s->first_rect_frame >= (int)ImGui::GetFrameCount()) {
            if (++self.wait_frames < max_wait)
                return false;
            return true;
        }
        if (s->layout_frame == (int)ImGui::GetFrameCount() && !s->fixed) {
            if (++self.wait_frames < max_wait)
                return false;
            return true;
        }
        if (x_axis) {
            if (left) { pos.x = s->rect_min.x - spacing; pivot.x = 1.0f; }
            else      { pos.x = s->rect_max.x + spacing; pivot.x = 0.0f; }
        } else {
            pos.y = s->rect_max.y + spacing; pivot.y = 0.0f;
        }
        return true;
    }

    std::unordered_map<std::string, WinState> states;
};

static void FixedWidthCallback(ImGuiSizeCallbackData* d) {
    d->DesiredSize.x =
        static_cast<float>(reinterpret_cast<std::size_t>(d->UserData));
}

// Clamps the content fit to max_size (seed_scale-adjusted), then chains to the table's size_cb.
static void FitCapCallback(ImGuiSizeCallbackData* d) {
    const Options* o = static_cast<const Options*>(d->UserData);
    if (o == nullptr)
        return;
    const float s = Manager::Get().seed_scale;
    if (d->DesiredSize.x > o->max_size.x * s) d->DesiredSize.x = o->max_size.x * s;
    if (d->DesiredSize.y > o->max_size.y * s) d->DesiredSize.y = o->max_size.y * s;
    if (o->size_cb != nullptr)
        o->size_cb(d);
}

template <typename Body>
bool Window(const char* name, const Options& o, Body&& body) {
    Manager& m = Manager::Get();
    m.sync_frame();

    Manager::WinState& st = m.state(name, o);
    if (!st.open) {
        st.has_rect = false;
        return false;
    }

    ImGuiWindowFlags flags = o.flags | ImGuiWindowFlags_NoSavedSettings;
    if (o.fixed)
        flags |= ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize;
    if (o.fixed || o.fixed_width > 0.0f)
        flags |= ImGuiWindowFlags_AlwaysAutoResize;
    const bool fit_content =
        !o.fixed && o.max_size.x > 0.0f && o.max_size.y > 0.0f;
    if (fit_content)
        flags |= ImGuiWindowFlags_AlwaysAutoResize;
    // max_size owns the size every frame; a seed would only fight it.
    assert(!(fit_content && o.initial_size.x > 0.0f && o.initial_size.y > 0.0f));
    /* fixed_width owns the constraint slot, so max_size would be silently
       dropped; FitCapCallback chains into size_cb via the Options as UserData,
       not the entry's size_cb_data. */
    assert(!(fit_content && (o.fixed_width > 0.0f || o.size_cb_data != nullptr)));

    const bool relayout = o.fixed || st.applied_generation != m.generation ||
                          st.applied_slot != o.slot;

    if (relayout) {
        Options o2 = o;
        if (!o2.default_open && o2.open_centered && !o2.fixed &&
            o2.left_of == nullptr && o2.right_of == nullptr &&
            o2.below == nullptr) {
            o2.slot = Slot::Center;
        }
        ImVec2 pos, pivot;
        if (!m.resolve(o2, st, pos, pivot))
            return false;
        st.wait_frames = 0;
        st.applied_generation = m.generation;
        st.applied_slot = o.slot;
        st.layout_frame = (int)ImGui::GetFrameCount();

        if (o.initial_size.x > 0.0f && o.initial_size.y > 0.0f) {
            ImGui::SetNextWindowSize(ImVec2(o.initial_size.x * m.seed_scale,
                                            o.initial_size.y * m.seed_scale),
                                     ImGuiCond_Always);
        } else {
            // One-shot content fit: the user can resize freely from frame two on.
            flags |= ImGuiWindowFlags_AlwaysAutoResize;
        }
        ImGui::SetNextWindowPos(pos, ImGuiCond_Always, pivot);
        ImGui::SetNextWindowCollapsed(false, ImGuiCond_Always);
        /* Trap: relayout is EVERY frame for a fixed window, so this pins its
           scroll to the top -- the wheel is erased before render. A window with
           more content than the viewport must follow Controls instead (#1421). */
        ImGui::SetNextWindowScroll(ImVec2(0.0f, 0.0f));
    }

    if (o.fixed_width > 0.0f) {
        // GetFontSize() includes the DPI scale, so width follows "Apply DPI".
        ImGui::SetNextWindowSizeConstraints(
            ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, FLT_MAX),
            FixedWidthCallback,
            reinterpret_cast<void*>(
                static_cast<std::size_t>(o.fixed_width * ImGui::GetFontSize())));
    } else if (fit_content || o.size_cb != nullptr) {
        // FitCapCallback's UserData (the Options) is valid until Begin().
        ImGui::SetNextWindowSizeConstraints(
            ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, FLT_MAX),
            fit_content ? &FitCapCallback : o.size_cb,
            fit_content ? const_cast<void*>(reinterpret_cast<const void*>(&o))
                        : o.size_cb_data);
    }

    bool* p_open = o.closable ? &st.open : nullptr;
    const bool visible = ImGui::Begin(name, p_open, flags);
    if (visible)
        body();
    ImGui::End();

    m.cache_rect(name);
    return visible;
}

inline bool IsOpen(const char* name) {
    const Manager::WinState* st = Manager::Get().find(name);
    return st != nullptr && st->open;
}

inline void SetOpen(const char* name, bool open) {
    Manager::Get().set_open(name, open);
}

} // namespace ui

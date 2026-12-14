// uiinput.cpp -- see uiinput.h. With IMGUI_ENABLE_TEST_ENGINE defined (the
// Makefile defines it) imgui reports each drawn item through the
// IMGUI_TEST_ENGINE_ITEM_* hooks; implementing those hooks here is what makes
// a widget addressable by name rather than by window pixel.

#include "uiinput.h"

#include <imgui.h>
#include <imgui_internal.h>   // ImGuiContext, ImGuiWindow, ImRect, the hook decls

#include <SDL3/SDL.h>

#include <algorithm>
#include <cassert>
#include <cfloat>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "fmt.h"         // lowerCase: one ASCII fold
#include "game.h"
#include "siminput.h"   // UiClick

const char *uiWindowAtPixel(int px, int py) {
    ImGuiContext *gc = ImGui::GetCurrentContext();
    assert(gc != nullptr);
    /* imgui.cpp:5546: WantCaptureMouse comes from has_open_popup alone, so
       while any popup is open NO world pixel is clickable -- report the popup
       instead of the window whose rect happens to cover the pixel. */
    if(gc->OpenPopupStack.Size > 0) {
        ImGuiWindow *top = gc->OpenPopupStack.back().Window;
        return top != nullptr ? top->Name : "an open popup";
    }
    /* imgui's own hit-test, not a copy: UpdateHoveredWindowAndCaptureFlags
       calls this, so padding/z-order/flags cannot drift on an imgui bump. */
    ImGuiWindow *hovered = nullptr;
    ImGui::FindHoveredWindowEx(ImVec2((float)px, (float)py), false, &hovered, nullptr);
    return hovered != nullptr ? hovered->Name : nullptr;
}

namespace {

struct UiItem {
    ImGuiID id;
    ImRect rect;      // the item's rect, in viewport coordinates
    ImRect visible;   // ... clipped to its window's clip rect when drawn
    std::string window;
    std::string label;
    /* Drawn, but with part of it outside the window's clip rect: the tail of a long
       row in a frame too narrow for it. Different from an item with no visible
       interior -- that one is gone, this one hides a piece of itself (#1394). */
    bool cut = false;
    /* A BeginDisabled() item still registers and still becomes HoveredId
       (imgui.cpp:5078), so a click on it looks clean and activates nothing.
       Record it and refuse. */
    bool disabled = false;
    /* uiText() readout row: Text has no item id, nothing to hover or press, so
       findMatches()/labelOf() skip it -- here to be READ (#601). */
    bool text = false;
};

// The items of the imgui pass that just finished, and of the one in flight;
// the frame hook rotates the pair before imgui starts the next pass.
std::vector<UiItem> g_done;
std::vector<UiItem> g_filling;

// The click currently between press and release, and the item it was aimed
// at (0 = none). imgui needs the press and release on different frames, so
// only one is ever in flight.
UiClick *g_press = nullptr;
ImGuiID g_press_id = 0;
float g_press_x = 0.0f;
float g_press_y = 0.0f;

// Park the cursor on the frame after a release (see uiInputFrame).
bool g_park_next = false;

/* The --ui-type whose field was just focused, and how far its typing got.
   Three frames: select-all is edge-triggered (press and release cannot share a
   frame), and the chars must arrive after the selection exists or they append. */
UiClick *g_type = nullptr;
enum { kTypeSelectDown, kTypeSelectUp, kTypeChars };
int g_type_phase = kTypeSelectDown;

// Time allowed for a window to open and settle before --ui-click gives up, on
// the schedule clock (Game::schedClockMs), so under --sim-steps it is TICKS.
const Uint32 kUiClickRetryMs = 2000;

// Wrap-safe form of `now >= at + kUiClickRetryMs` for a wrapping Uint32 clock.
bool pastDeadline(Uint32 now, Uint32 at) {
    return now >= at && now - at >= kUiClickRetryMs;
}

/* A rect with no interior: imgui clips an out-of-window item by inverting an
   axis, and an item that drew nothing leaves Min == Max. GetArea() cannot be
   the test -- inverted on BOTH axes it multiplies out POSITIVE. */
bool noInterior(const ImRect &r) {
    return r.Min.x >= r.Max.x || r.Min.y >= r.Max.y;
}

/* Wider than the window holding it -- half of #1394: a cut row reads as a full-width
   rect unless someone asks, and the half-pixel slack is because --ui-list prints whole
   pixels. X only: a row leaving the BOTTOM of a scroll list is what scrolling is. */
bool cutByClip(const ImRect &item, const ImRect &clip) {
    const float e = 0.5f;
    return item.Min.x < clip.Min.x - e || item.Max.x > clip.Max.x + e;
}

/* Compare a path segment against a registered label EXACTLY: imgui's "##id"
   disambiguators are part of the label and --ui-list prints them. Stripping
   them would collapse suffixed rows into one unaddressable name. */
bool exactEq(std::string_view a, std::string_view b) {
    return a == b;
}

/* A registered window name matches the window half of a path when it is that
   segment exactly, or a deeper child of it: imgui names a BeginChild window
   "Parent/child_XXXXXXXX", so a qualified path has to reach children. A
   parent and child sharing a label report "ambiguous", not a quiet pick. */
bool windowEq(std::string_view reg, std::string_view win) {
    if(exactEq(reg, win)) { return true; }
    return reg.size() > win.size() && reg.compare(0, win.size(), win) == 0
        && reg[win.size()] == '/';
}

/* Items matching `path`: a qualified "Window/Label" is tried at every '/'
   rightmost first (window names and labels both contain slashes), else the
   whole path is the label. Readout rows are skipped -- aiming at one reports
   "not found" like a renamed button (#601). */
void findMatches(const std::string &path, std::vector<const UiItem *> &out) {
    out.clear();
    for(size_t slash = path.size(); slash-- > 0; ) {
        if(path[slash] != '/') { continue; }
        const std::string_view win(path.data(), slash);
        const std::string_view lab(path.data() + slash + 1, path.size() - slash - 1);
        for(const UiItem &it : g_done) {
            if(it.text) { continue; }
            if(windowEq(it.window, win) && exactEq(it.label, lab)) {
                out.push_back(&it);
            }
        }
        if(!out.empty()) { return; }
    }
    for(const UiItem &it : g_done) {
        if(it.text) { continue; }
        if(exactEq(it.label, path)) { out.push_back(&it); }
    }
}

/* Lower-cased words of a path half, for the near-miss note below. */
std::vector<std::string> wordsOf(const std::string &s) {
    std::vector<std::string> w;
    std::string cur;
    for(char c : s) {
        if(c == ' ' || c == '/' || c == ',') {
            if(!cur.empty()) { w.push_back(lowerCase(cur)); cur.clear(); }
        } else { cur += c; }
    }
    if(!cur.empty()) w.push_back(lowerCase(cur));
    return w;
}

/* A missed click path is usually the other name column: the Windows panel draws
   WinDef::label while a path names a window by WinDef::name (#1431, uiwins.h
   carries which windows differ). */
std::string nearMissNote(const std::string &path) {
    const size_t slash = path.find_last_of('/');
    const std::string win = slash == std::string::npos
                          ? std::string() : path.substr(0, slash);
    const std::vector<std::string> want =
        wordsOf(slash == std::string::npos ? path : path.substr(slash + 1));
    if(want.empty()) { return std::string(); }
    const std::vector<std::string> wantWin = wordsOf(win);
    std::vector<std::pair<int, std::string>> ranked;   // score, "Window/Label"
    for(const UiItem &it : g_done) {
        if(it.text || it.label.empty()) { continue; }
        int lab = 0, same_win = 0;
        for(int which = 0; which < 2; ++which) {
            const std::vector<std::string> have =
                wordsOf(which == 0 ? it.label : it.window);
            const std::vector<std::string> &need = which == 0 ? want : wantWin;
            for(const std::string &w : need) {
                for(const std::string &h : have) {
                    if(h == w) { if(which == 0) { ++lab; } else { ++same_win; } break; }
                }
            }
        }
        // The LABEL has to be near: a row only sharing the window is a guess at
        // the name the author meant, not a hint at it.
        if(lab <= 0) { continue; }
        const int score = 2 * lab + same_win;
        const std::string pair = it.window + "/" + it.label;
        bool seen = false;
        for(const std::pair<int, std::string> &r : ranked) {
            if(r.second == pair) { seen = true; break; }
        }
        if(!seen) ranked.push_back(std::make_pair(score, pair));
    }
    if(ranked.empty()) { return std::string(); }
    std::stable_sort(ranked.begin(), ranked.end(),
                     [](const std::pair<int, std::string> &a,
                        const std::pair<int, std::string> &b) {
                         return a.first > b.first;
                     });
    std::string out = " -- close:";
    for(size_t i = 0; i < ranked.size() && i < 3; ++i) {
        out += " \"" + ranked[i].second + "\"";
    }
    return out;
}

const char *labelOf(ImGuiID id) {
    for(const UiItem &it : g_done) {
        /* Text rows must never answer an id lookup: a missed click leaves
           HoveredId 0, and naming a text row would invent a reason (#601). */
        if(it.text) { continue; }
        if(it.id == id && !it.label.empty()) { return it.label.c_str(); }
    }
    return nullptr;
}

/* A row can sit under a window's OWN chrome (title bar, dock border, splitter): those
   register with an id and no label, so the refusal read "nothing was hovered" while the
   pointer was on chrome the registry already had a rect for (#1560). */
std::string chromeNote(ImGuiID id) {
    for(const UiItem &it : g_done) {
        if(it.id == 0 || it.id != id || !it.label.empty()) { continue; }
        char rect[64];
        snprintf(rect, sizeof(rect), "%.0f,%.0f-%.0f,%.0f",
                 it.rect.Min.x, it.rect.Min.y, it.rect.Max.x, it.rect.Max.y);
        std::string note = " (the pointer is on unlabelled window chrome at rect=";
        note += rect;
        note += " -- the row aimed at is under it)";
        return note;
    }
    return std::string();
}

/* The dump is one line per item, read by line; readout rows (#601) carry game text, so
   escape what the parser has to read back. Backslash FIRST, or the escapes are not
   decodable -- and a label ending in one used to swallow the rest of the row. */
std::string dumpField(const std::string &s) {
    std::string out;
    out.reserve(s.size());
    for(const char c : s) {
        if(c == '\\') { out += "\\\\"; }
        else if(c == '"') { out += "\\\""; }
        else if(c == '\n') { out += "\\n"; }
        else { out += c; }
    }
    return out;
}

// The live registry, for --ui-list: what can I click here, and what is it
// called?
void dumpUiItems(Uint32 now_ms) {
    printf("[uilist] loop=%.2fs items=%zu\n", now_ms / 1000.0, g_done.size());
    for(const UiItem &it : g_done) {
        if(it.label.empty()) { continue; }   // window title bars, decorations
        // A clipped item's rect is not clickable: say so, rather than have
        // --ui-click refuse a rect the dump advertised as live.
        const bool clipped = noInterior(it.visible);
        // ` text` marks a readout row: printable for the harness, never
        // clickable (#601). ` cut` says the rect is wider/taller than the window,
        // so the printed rect is not all the player sees (#1394).
        printf("[uilist] window=\"%s\" label=\"%s\" rect=%.0f,%.0f-%.0f,%.0f%s%s%s%s\n",
               dumpField(it.window).c_str(), dumpField(it.label).c_str(),
               it.rect.Min.x, it.rect.Min.y, it.rect.Max.x, it.rect.Max.y,
               clipped ? " clipped" : "", it.cut ? " cut" : "",
               it.disabled ? " disabled" : "",
               it.text ? " text" : "");
    }
    fflush(stdout);
}

void failClick(const UiClick &c, Uint32 now_ms, const std::string &why) {
    printf("[uiclick] loop=%.2fs path=\"%s\" FAILED %s\n",
           now_ms / 1000.0, c.path.c_str(), why.c_str());
    fflush(stdout);
}

void failScroll(const UiScroll &s, Uint32 now_ms, const std::string &why) {
    printf("[uiscroll] loop=%.2fs target=\"%s\" FAILED %s\n",
           now_ms / 1000.0, s.target.c_str(), why.c_str());
    fflush(stdout);
}

/* Where --ui-scroll puts the cursor: an item's visible centre, else its
   window's. A bare window name is a window target -- how a combo popup (rows
   labelled, window not) is scrolled; "Name/" insists on that reading. Pos/Size
   not ClipRect: at NewFramePre a popup's clip rect can still be the viewport. */
bool scrollPoint(const std::string &targetIn, float &x, float &y,
                 std::string &why, bool &fatal) {
    fatal = false;
    /* A trailing '/' demands the WINDOW named this, even where a row wears the
       same name. A bare name takes the window only when it can scroll: a window
       with no scroll range cannot be what the caller meant (#1422). */
    const bool windowOnly = !targetIn.empty() && targetIn.back() == '/';
    const std::string target = windowOnly
                             ? targetIn.substr(0, targetIn.size() - 1) : targetIn;
    /* A live, scrollable window is checked BEFORE the item scan: when a name is both a
       window and a row, the window is the reading that can scroll anything. With a
       path plus the slash, the path's WINDOW part is what the slash asked for. */
    const size_t slash = target.find_last_of('/');
    const std::string winPart = slash == std::string::npos
                              ? target : target.substr(0, slash);
    if(windowOnly || slash == std::string::npos) {
        ImGuiWindow *named = ImGui::FindWindowByName(winPart.c_str());
        if(named != nullptr && named->Active && named->Size.x > 0.0f
           && named->Size.y > 0.0f && !named->Collapsed
           && !(named->Flags & ImGuiWindowFlags_NoScrollWithMouse)
           && named->ScrollMax.y > 0.0f) {
            if(!windowOnly) {
                // Only a bare name can be ambiguous; `Name/` already chose this
                // reading, so the row scan would be thrown away.
                std::vector<const UiItem *> rows;
                findMatches(target, rows);
                if(!rows.empty()) {
                    why = "ambiguous (\"" + target + "\" is both a live, scrollable "
                        "window and " + std::to_string(rows.size()) + " row(s)) -- "
                        "scroll the window as \"" + target + "/\", or name a row as "
                        "Window/Label";
                    fatal = true;
                    return false;
                }
            }
            x = named->Pos.x + named->Size.x * 0.5f;
            y = named->Pos.y + named->Size.y * 0.5f;
            const ImGuiViewport *vp = ImGui::GetMainViewport();
            if(vp != nullptr
               && (x < vp->Pos.x || y < vp->Pos.y
                   || x > vp->Pos.x + vp->Size.x || y > vp->Pos.y + vp->Size.y)) {
                why = "off screen (the target's centre is outside the viewport)";
                return false;
            }
            return true;
        }
        if(windowOnly) {
            /* The slash asked for THIS reading: do not fall through and scroll a
               row that happens to wear the name. */
            why = named != nullptr && named->Active
                ? "not scrollable (the target has no vertical scroll range)"
                : "not found (no such window open; --ui-list dumps what is)";
            return false;
        }
    }
    std::vector<const UiItem *> hits;
    findMatches(target, hits);
    if(hits.size() > 1) {
        why = "ambiguous (" + std::to_string(hits.size())
            + " matches) -- qualify it as Window/Label";
        fatal = true;
        return false;
    }
    const UiItem *hit = hits.empty() ? nullptr : hits[0];
    const char *winName = hit != nullptr ? hit->window.c_str()
                                         : target.c_str();
    ImGuiWindow *w = ImGui::FindWindowByName(winName);
    /* Active/ScrollMax still describe the previous pass at NewFramePre. */
    if(w == nullptr || !w->Active || w->Size.x <= 0.0f || w->Size.y <= 0.0f) {
        why = "not found (no such window or item drawn within 2.0s; "
              "--ui-list dumps what is)";
        return false;
    }
    if(w->Collapsed || (w->Flags & ImGuiWindowFlags_NoScrollWithMouse)
       || w->ScrollMax.y <= 0.0f) {
        why = "not scrollable (the target has no vertical scroll range)";
        return false;
    }
    if(hit != nullptr && hit->visible.GetArea() > 0.0f) {
        x = (hit->visible.Min.x + hit->visible.Max.x) * 0.5f;
        y = (hit->visible.Min.y + hit->visible.Max.y) * 0.5f;
    } else {
        x = w->Pos.x + w->Size.x * 0.5f;
        y = w->Pos.y + w->Size.y * 0.5f;
    }
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    if(vp != nullptr
       && (x < vp->Pos.x || y < vp->Pos.y
           || x > vp->Pos.x + vp->Size.x || y > vp->Pos.y + vp->Size.y)) {
        why = "off screen (the target's centre is outside the viewport)";
        return false;
    }
    return true;
}

// The NewFramePre hook this module installs (0 = not installed).
ImGuiID g_hook = 0;

/* One imgui frame's work: rotate the registry, serve --ui-list, advance the
   click state machine. A NewFramePre hook rather than the game loop: the SDL3
   backend queues its own mouse events inside NewFrame and they are consumed in
   queue order, so ours must land last. */
void uiInputFrame(ImGuiContext *ctx, ImGuiContextHook *hook) {
    Game &g = *static_cast<Game *>(hook->UserData);
    ImGuiIO &io = ctx->IO;

    // The pass that just finished is the map we aim at.
    g_done.swap(g_filling);
    g_filling.clear();

    const Uint32 now = g.schedClockMs();  // sim ms under --sim-steps (#472)

    /* One dump per --ui-list time, each firing once; two times inside the same
       frame gap both dump here, so cases count dumps not frame cadence. */
    for(int &ms : g.args.ui_list_ms) {
        if(ms >= 0 && now >= (Uint32)ms) {
            dumpUiItems(now);
            ms = -1;
        }
    }

    /* Park a frame AFTER a release, never on it: ButtonBehavior only reports
       pressed if the item is still hovered when the button comes up. */
    if(g_park_next) {
        io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
        g_park_next = false;
    }

    if(g_press != nullptr) {
        UiClick &c = *g_press;
        /* HoveredId here is last frame's -- what we aimed at on the press. If
           it differs, the window moved or the point is covered, and imgui will
           activate whatever IS there: say so, not a clean click. */
        bool failed = false;
        if(ctx->HoveredId != g_press_id) {
            const char *lab = labelOf(ctx->HoveredId);
            failClick(c, now, lab != nullptr
                ? std::string("MISMATCH hovered \"") + lab
                  + "\" at release (the item moved or is covered)"
                : "MISMATCH nothing was hovered at release"
                  + chromeNote(ctx->HoveredId));
            failed = true;
        } else if(ctx->HoveredIdIsDisabled) {
            // It turned disabled between the pass we aimed at and the press.
            failClick(c, now, "disabled at release (the gate closed between the"
                              " frame we aimed at and the frame we pressed)");
            failed = true;
        }
        // Re-assert the position: the backend may have queued its own since.
        io.AddMousePosEvent(g_press_x, g_press_y);
        io.AddMouseButtonEvent(0, false);
        g_press = nullptr;
        g_press_id = 0;
        c.up_sent = true;
        c.done = true;
        g_park_next = true;
        /* Only type if the click landed: typing goes to whatever has keyboard
           focus, and after a failed click that is not the field the case named. */
        if(!failed && !c.type_after.empty()) {
            c.done = false;
            g_type = &c;
            g_type_phase = kTypeSelectDown;
        }
        return;
    }

    if(g_type != nullptr) {
        UiClick &c = *g_type;
        /* Select all before typing. These fields open pre-filled ("game1",
           "save1"), so characters alone would append to what the case did not
           ask for. */
        if(g_type_phase == kTypeSelectDown) {
            io.AddKeyEvent(ImGuiMod_Ctrl, true);
            io.AddKeyEvent(ImGuiKey_A, true);
            g_type_phase = kTypeSelectUp;
        } else if(g_type_phase == kTypeSelectUp) {
            io.AddKeyEvent(ImGuiKey_A, false);
            io.AddKeyEvent(ImGuiMod_Ctrl, false);
            g_type_phase = kTypeChars;
        } else {
            io.AddInputCharactersUTF8(c.type_after.c_str());
            printf("[uitype] loop=%.2fs path=\"%s\" typed=\"%s\"\n",
                   now / 1000.0, c.path.c_str(), c.type_after.c_str());
            fflush(stdout);
            c.done = true;
            g_type = nullptr;
        }
        return;
    }

    /* --ui-scroll takes two frames: imgui trickles a wheel queued behind a
       mouse-position event, so park the cursor over the target first. */
    for(UiScroll &s : g.args.ui_scrolls) {
        if(s.done || now < s.at_ms) { continue; }
        float x = 0.0f, y = 0.0f;
        std::string why;
        bool fatal = false;
        if(!scrollPoint(s.target, x, y, why, fatal)) {
            if(fatal || pastDeadline(now, s.at_ms)) {
                failScroll(s, now, why);
                s.done = true;
            }
            break;
        }
        if(!s.positioned) {
            io.AddMousePosEvent(x, y);
            s.positioned = true;
            printf("[uiscroll] loop=%.2fs target=\"%s\" at=%.0f,%.0f aimed\n",
                   now / 1000.0, s.target.c_str(), x, y);
            fflush(stdout);
            break;
        }
        io.AddMousePosEvent(x, y);
        io.AddMouseWheelEvent(0.0f, (float)s.notches);
        printf("[uiscroll] loop=%.2fs target=\"%s\" at=%.0f,%.0f notches=%d\n",
               now / 1000.0, s.target.c_str(), x, y, s.notches);
        fflush(stdout);
        s.done = true;
        g_park_next = true;
        /* Do not let a click due this same frame press against a wheel imgui
           will defer: it would release against the pre-scroll layout. */
        return;
    }

    std::vector<const UiItem *> hits;
    for(UiClick &c : g.args.ui_clicks) {
        if(c.done || c.down_sent || now < c.at_ms) { continue; }
        findMatches(c.path, hits);
        if(hits.empty()) {
            if(pastDeadline(now, c.at_ms)) {
                failClick(c, now, "not found (no such item drawn within 2.0s;"
                                  " --ui-list dumps what is)" + nearMissNote(c.path));
                c.done = true;
            }
            continue;
        }
        if(hits.size() > 1) {
            /* Distinct candidates in draw order: repeats of the same
               window/label pair are one problem, not many. */
            std::vector<std::string> cands;
            for(const UiItem *it : hits) {
                const std::string pair = it->window + "/" + it->label;
                bool seen = false;
                for(const std::string &s : cands) { if(s == pair) { seen = true; break; } }
                if(!seen && cands.size() < 4) { cands.push_back(pair); }
            }
            std::string why = "ambiguous (" + std::to_string(hits.size()) + " matches";
            if(cands.size() > 1) {
                why += ":";
                for(const std::string &s : cands) { why += " \"" + s + "\""; }
                why += ") -- qualify it as Window/Label";
            } else {
                why += ", all in \"" + cands[0] + "\") -- the labels are"
                       " identical; give the widgets distinct ## ids";
            }
            failClick(c, now, why);
            c.done = true;
            continue;
        }
        /* A --sim-mouse gesture may be holding the button; imgui filters a
           duplicate press, so pressing now would log a click that never lands. */
        if(io.MouseDown[0]) {
            if(pastDeadline(now, c.at_ms)) {
                failClick(c, now, "blocked (the left button is already down --"
                                  " a --sim-mouse gesture overlaps this click)");
                c.done = true;
            }
            continue;
        }
        const UiItem &hit = *hits[0];
        /* A disabled widget swallows the click and reads as a clean press,
           failing later; refuse here, where the reason is known. */
        if(hit.disabled) {
            failClick(c, now, "disabled (the widget is greyed out -- the gate"
                              " that greys it is what this case should assert)");
            c.done = true;
            continue;
        }
        /* ItemAdd fires before imgui's clip early-out, so an item scrolled out
           of its window registers with a rect that would land the click on
           whatever is drawn there (#1241). The registry rebuilds every frame:
           a zero-area rect is a wait, not a verdict. */
        if(hit.visible.GetArea() <= 0.0f) {
            if(pastDeadline(now, c.at_ms)) {
                failClick(c, now, "clipped (the item is scrolled out of view)");
                c.done = true;
            } else if(!c.waited) {
                /* Once, so a red run says whether the wait branch fired. */
                c.waited = true;
                printf("[uiclick] loop=%.2fs path=\"%s\" waiting (registered"
                       " with no geometry this frame)\n",
                       now / 1000.0, c.path.c_str());
                fflush(stdout);
            }
            continue;
        }
        const float cx = (hit.visible.Min.x + hit.visible.Max.x) * 0.5f;
        const float cy = (hit.visible.Min.y + hit.visible.Max.y) * 0.5f;
        if(cx < 0.0f || cy < 0.0f || cx > io.DisplaySize.x || cy > io.DisplaySize.y) {
            failClick(c, now, "off screen (the item is outside the viewport)");
            c.done = true;
            continue;
        }
        io.AddMousePosEvent(cx, cy);
        io.AddMouseButtonEvent(0, true);
        c.down_sent = true;
        g_press = &c;
        g_press_id = hit.id;
        g_press_x = cx;
        g_press_y = cy;
        printf("[uiclick] loop=%.2fs path=\"%s\" window=\"%s\" label=\"%s\" "
               "at=%.0f,%.0f pressed\n",
               now / 1000.0, c.path.c_str(), hit.window.c_str(),
               hit.label.c_str(), cx, cy);
        fflush(stdout);
        break;   // released next frame; no second press until then
    }
}

}  // namespace

void emit_ui_input(Game &g) {
    ImGuiContext *ctx = ImGui::GetCurrentContext();
    if(ctx == nullptr) { return; }

    /* Armed only while work remains: the registry allocates per item per frame
       and a finished test should not pay it. The hook stays installed; what
       stops is the item collection it reads. */
    bool pending = false;
    for(const int ms : g.args.ui_list_ms) {
        if(ms >= 0) { pending = true; break; }
    }
    for(const UiClick &c : g.args.ui_clicks) {
        if(!c.done) { pending = true; break; }
    }
    for(const UiScroll &s : g.args.ui_scrolls) {
        if(!s.done) { pending = true; break; }
    }
    if(g_press != nullptr) { pending = true; }
    ctx->TestEngineHookItems = pending;
    if(!pending || g_hook != 0) { return; }

    ImGuiContextHook hook;
    hook.Type = ImGuiContextHookType_NewFramePre;
    hook.Callback = uiInputFrame;
    hook.UserData = &g;
    g_hook = ImGui::AddContextHook(ctx, &hook);
}

// The four symbols imgui's test-engine macros reference; all must link when
// imgui is built with IMGUI_ENABLE_TEST_ENGINE, including Log (never called).
void ImGuiTestEngineHook_ItemAdd(ImGuiContext *ctx, ImGuiID id, const ImRect &bb,
                                 const ImGuiLastItemData *item_data) {
    if(ctx == nullptr || ctx->CurrentWindow == nullptr) { return; }
    ImGuiWindow *w = ctx->CurrentWindow;
    /* Begin() registers the window itself and its title bar; neither is a
       widget, and a window-root entry would shadow -- and so ambiguise -- a
       button sharing the window's name. */
    if(id == 0 || id == w->ID || id == w->MoveId) { return; }
    UiItem it;
    it.id = id;
    // bb is the NAV rect, which spans a whole table row or tree node for some
    // widgets; the drawn rect is what ButtonBehavior hit-tests.
    it.rect = item_data != nullptr ? item_data->Rect : bb;
    it.visible = it.rect;
    it.visible.ClipWith(w->ClipRect);
    it.cut = cutByClip(it.rect, w->ClipRect);
    it.window = w->Name ? w->Name : "";
    it.disabled = item_data != nullptr
               && (item_data->ItemFlags & ImGuiItemFlags_Disabled) != 0;
    g_filling.push_back(std::move(it));
}

void ImGuiTestEngineHook_ItemInfo(ImGuiContext *ctx, ImGuiID id, const char *label,
                                  ImGuiItemStatusFlags flags) {
    // ItemAdd registered this id earlier in the same pass; fill its label in.
    for(size_t i = g_filling.size(); i-- > 0; ) {
        if(g_filling[i].id == id) {
            if(g_filling[i].label.empty()) { g_filling[i].label = label ? label : ""; }
            return;
        }
    }
}

void ImGuiTestEngineHook_Log(ImGuiContext *ctx, const char *fmt, ...) {}

const char *ImGuiTestEngine_FindItemDebugLabel(ImGuiContext *ctx, ImGuiID id) {
    return labelOf(id);
}

/* The id a combo is about to submit, or 0 when it will submit nothing.
   BeginCombo derives it with window->GetID(label), so asking the same question
   BEFORE the call is exact; asking which item is "last" afterwards is not. */
static ImGuiID comboItemID(const char *label) {
    ImGuiContext *ctx = ImGui::GetCurrentContext();
    if(ctx == nullptr || !ctx->TestEngineHookItems) { return 0; }
    ImGuiWindow *w = ImGui::GetCurrentWindow();
    if(w->SkipItems) { return 0; }
    return w->GetID(label);
}

/* Hand the registry the label imgui never reported: ItemAdd registered this id
   with an empty label and ITEM_INFO fills only empty ones, so a widget that
   named itself keeps its own name. */
static void labelComboItem(ImGuiID id, const char *label) {
    if(id == 0) { return; }
    ImGuiContext *ctx = ImGui::GetCurrentContext();
    if(ctx == nullptr) { return; }
    ImGuiTestEngineHook_ItemInfo(ctx, id, label, 0);
}

bool uiCombo(const char *label, int *current,
             const char *items_separated_by_zeros) {
    const ImGuiID id = comboItemID(label);
    const bool changed = ImGui::Combo(label, current, items_separated_by_zeros);
    labelComboItem(id, label);
    return changed;
}

bool uiCombo(const char *label, int *current, const char *const *items, int count) {
    const ImGuiID id = comboItemID(label);
    const bool changed = ImGui::Combo(label, current, items, count);
    labelComboItem(id, label);
    return changed;
}

bool uiBeginCombo(const char *label, const char *preview_value,
                  ImGuiComboFlags flags) {
    const ImGuiID id = comboItemID(label);
    const bool open = ImGui::BeginCombo(label, preview_value, flags);
    // Before the popup's own items are submitted, while our entry is still the
    // newest for this id.
    labelComboItem(id, label);
    return open;
}

/* Give the registry a row imgui never reported -- why the #251 combo trick
   cannot work here: TextEx has no ITEM_INFO (imgui_widgets.cpp:161), so there
   is no label to backfill. The drawn string IS the label; id stays 0 and text
   is set, so the row dumps and is never aimed at. */
static void registerTextRow(const char *beg, const char *end) {
    ImGuiContext *ctx = ImGui::GetCurrentContext();
    if(ctx == nullptr || !ctx->TestEngineHookItems) { return; }
    ImGuiWindow *w = ImGui::GetCurrentWindow();
    if(w == nullptr || w->SkipItems) { return; }   // nothing was drawn
    /* TextEx closed that item, so it is the one imgui holds; a future wrapper
       registering after another widget's ItemAdd trips this instead of
       labelling someone else's rect. */
    assert(ctx->LastItemData.ID == 0);
    UiItem it;
    it.id = 0;
    it.rect = ctx->LastItemData.Rect;
    it.visible = it.rect;
    it.visible.ClipWith(w->ClipRect);
    it.cut = cutByClip(it.rect, w->ClipRect);
    it.window = w->Name ? w->Name : "";
    it.label.assign(beg, end);
    it.text = true;
    g_filling.push_back(std::move(it));
}

void uiText(const char *fmt, ...) {
    /* Format into imgui's temp buffer exactly as TextV does, then draw those
       bytes: screen row and registered label are the same text, no copies. */
    va_list args;
    va_start(args, fmt);
    const char *beg, *end;
    ImFormatStringToTempBufferV(&beg, &end, fmt, args);
    va_end(args);
    ImGui::TextEx(beg, end);
    registerTextRow(beg, end);
}

void uiTextId(const char *shown, const char *id) {
    /* Two strings deliberately: TextEx draws verbatim, so a "##" in the shown
       text would be painted on screen (#1022 shipped that wrong). The id goes
       into the registry entry alone; the rect is the drawn text's. */
    ImGui::TextUnformatted(shown);
    std::string full(shown);
    full += "##";
    full += id;
    registerTextRow(full.data(), full.data() + full.size());
}

void uiTextDisabled(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const char *beg, *end;
    ImFormatStringToTempBufferV(&beg, &end, fmt, args);
    va_end(args);
    // Bytes straight to TextEx (no re-formatting, so a '%' is just a character),
    // under the style's own disabled colour.
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);
    ImGui::TextEx(beg, end);
    ImGui::PopStyleColor();
    registerTextRow(beg, end);
}

// uiinput.cpp -- see uiinput.h.
//
// With IMGUI_ENABLE_TEST_ENGINE defined (the Makefile defines it) imgui
// reports every drawn item's id, bounding box and label through the
// IMGUI_TEST_ENGINE_ITEM_* hooks. Implementing those hooks here, instead of
// linking the Test Engine, is what makes a widget addressable by name rather
// than by window pixel.

#include "uiinput.h"

#include <imgui.h>
#include <imgui_internal.h>   // ImGuiContext, ImGuiWindow, ImRect, the hook decls

#include <SDL3/SDL.h>

#include <cassert>
#include <cfloat>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#include "game.h"
#include "siminput.h"   // UiClick

const char *uiWindowAtPixel(int px, int py) {
    ImGuiContext *gc = ImGui::GetCurrentContext();
    assert(gc != nullptr);
    /* imgui.cpp:5546 sets WantCaptureMouse from `has_open_popup` alone, so while
       anything is open NO world pixel is clickable -- report the popup instead of
       the window whose rect happens to cover the pixel, which would send the
       reader to move the wrong window. */
    if(gc->OpenPopupStack.Size > 0) {
        ImGuiWindow *top = gc->OpenPopupStack.back().Window;
        return top != nullptr ? top->Name : "an open popup";
    }
    /* imgui's own hit-test rather than a copy of it: this is the function
       UpdateHoveredWindowAndCaptureFlags calls, so the border padding, the z-order
       and the flag exemptions cannot drift from it on an imgui bump. */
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
    /* A BeginDisabled() item still registers, still gets a rect, and still
       becomes HoveredId when pointed at (imgui.cpp:5078 -- "when disabled we'll
       return false but still set HoveredId"). So a click aimed at it looks clean
       and activates nothing. Record it and refuse. */
    bool disabled = false;
    /* A readout row drawn by uiText(). imgui gives Text no item id, so there is
       nothing to hover and nothing to press: these rows are here to be READ, and
       findMatches() and labelOf() skip them (#601). */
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

/* The --ui-type whose field was just focused, and how far its typing has got.
   Three frames: imgui's select-all shortcut is edge-triggered, so the press and
   the release cannot share a frame, and the characters have to arrive after the
   selection exists or they append instead of replacing. */
UiClick *g_type = nullptr;
enum { kTypeSelectDown, kTypeSelectUp, kTypeChars };
int g_type_phase = kTypeSelectDown;

// Run time allowed for a window to open and settle before a --ui-click gives
// up. Measured on the schedule clock (Game::schedClockMs), so under --sim-steps
// this is 2000 ms of TICKS -- 120 frames at 60 Hz.
const Uint32 kUiClickRetryMs = 2000;

// Wrap-safe form of `now >= at + kUiClickRetryMs` for a wrapping Uint32 clock.
bool pastDeadline(Uint32 now, Uint32 at) {
    return now >= at && now - at >= kUiClickRetryMs;
}

/* A rect with no interior. imgui clips an item that fell out of its window by
   inverting an axis, and an item that drew nothing leaves Min == Max; either
   way there is no point inside it for a click to land on. GetArea() cannot be
   the test: a rect inverted on BOTH axes multiplies out POSITIVE. */
bool noInterior(const ImRect &r) {
    return r.Min.x >= r.Max.x || r.Min.y >= r.Max.y;
}

/* Compare a --ui-click path segment against a registered label EXACTLY.
   imgui's "##id" / "###id" disambiguators are part of the registered label
   and --ui-list prints them, so the dump is the source of truth. Stripping
   them would collapse every suffixed row to one unaddressable name; a wrong
   guess then fails loudly instead of hitting a lookalike. */
bool exactEq(std::string_view a, std::string_view b) {
    return a == b;
}

/* A registered window name matches the window half of a path when it is that
   segment exactly, or a deeper child of it. imgui names a BeginChild window
   "Parent/child_XXXXXXXX", so the intuitive path into a child panel used to be
   unreachable: --ui-click "Palette/Capsule (2m)##capsule" reported FAILED not
   found for a row the dump itself printed under
   window="Palette/palette_parts_7CAC8B23", which is why every palette case has
   to aim with a bare label (e2e 278) and cannot say WHICH window it means.
   The risk runs the other way: if a parent window and one of its children ever
   carry the SAME label, a correctly qualified path now reports "ambiguous (2
   matches)" instead of quietly picking one -- which is the loud failure this
   module asks for, not a mis-click. */
bool windowEq(std::string_view reg, std::string_view win) {
    if(exactEq(reg, win)) { return true; }
    return reg.size() > win.size() && reg.compare(0, win.size(), win) == 0
        && reg[win.size()] == '/';
}

/* The items matching `path`. A qualified "Window/Label" is tried at every '/'
   in the path, rightmost first -- window names and labels both contain
   slashes, so no single split rule works. Otherwise the whole path is the
   label, in any window.
   Readout rows (#601) are skipped: they exist to be dumped, not aimed at. A
   --ui-click that names one reports "not found" exactly as it does for a
   renamed button, which is the failure shape #601 asks to keep. */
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

const char *labelOf(ImGuiID id) {
    for(const UiItem &it : g_done) {
        /* A readout row has no id of its own, so it must never answer an id lookup:
           when a click missed everything, HoveredId is 0, and naming some text row as
           "what was hovered" would be an invented reason (#601). */
        if(it.text) { continue; }
        if(it.id == id && !it.label.empty()) { return it.label.c_str(); }
    }
    return nullptr;
}

/* The dump is one line per item and every consumer reads it by line -- an e2e
   EXPECT, or a case counting rows. Readout rows (#601) carry game text, so escape
   the two bytes that would break that contract: a quote closes the label="..."
   field, a newline starts a second line. */
std::string dumpField(const std::string &s) {
    std::string out;
    out.reserve(s.size());
    for(const char c : s) {
        if(c == '"') { out += "\\\""; }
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
        /* A readout row prints the text it drew, so a case can pin the number the
           player reads -- and a row whose value moves is a row whose EXPECT moves.
           ` text` marks it as not clickable (#601). */
        printf("[uilist] window=\"%s\" label=\"%s\" rect=%.0f,%.0f-%.0f,%.0f%s%s%s\n",
               dumpField(it.window).c_str(), dumpField(it.label).c_str(),
               it.rect.Min.x, it.rect.Min.y, it.rect.Max.x, it.rect.Max.y,
               clipped ? " clipped" : "", it.disabled ? " disabled" : "",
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

/* Where a --ui-scroll should put the cursor: an item's visible centre, else
   its window's centre. A bare window name is a window target -- that is how a
   combo popup, whose rows have labels but whose window does not, is scrolled.
   Pos/Size rather than ClipRect: at NewFramePre a popup's clip rect can still
   be the viewport. */
bool scrollPoint(const std::string &target, float &x, float &y,
                 std::string &why, bool &fatal) {
    fatal = false;
    /* A slash-free name that IS a live, scrollable window means that window, and
       is asked for BEFORE the item scan. The order used to be the other way
       round, so --ui-scroll 2500,"Controls",-10 resolved to the Title Menu's
       "Controls" BUTTON, read the TITLE Menu's ScrollMax (0) and reported "not
       scrollable" about a window the player never meant -- while the Controls
       window was live with 1014px of scroll range. A name that is both a window
       and a row is a coin flip today; the window is the reading that can scroll
       anything. */
    if(target.find('/') == std::string::npos) {
        ImGuiWindow *named = ImGui::FindWindowByName(target.c_str());
        if(named != nullptr && named->Active && named->Size.x > 0.0f
           && named->Size.y > 0.0f && !named->Collapsed
           && !(named->Flags & ImGuiWindowFlags_NoScrollWithMouse)
           && named->ScrollMax.y > 0.0f) {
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

/* One imgui frame's worth of work: rotate the registry, serve --ui-list, and
   advance the click state machine.

   A NewFramePre hook rather than the game loop because the SDL3 backend
   queues mouse-position events of its own inside NewFrame, and events are
   consumed in queue order -- NewFramePre runs ahead of them, so ours land
   last. */
void uiInputFrame(ImGuiContext *ctx, ImGuiContextHook *hook) {
    Game &g = *static_cast<Game *>(hook->UserData);
    ImGuiIO &io = ctx->IO;

    // The pass that just finished is the map we aim at.
    g_done.swap(g_filling);
    g_filling.clear();

    const Uint32 now = g.schedClockMs();  // sim ms under --sim-steps (#472)

    /* One dump per --ui-list time, each firing exactly once. Two times that
       fall inside the same frame gap both dump here: a case then counts its
       dumps instead of guessing the frame cadence. */
    for(int &ms : g.args.ui_list_ms) {
        if(ms >= 0 && now >= (Uint32)ms) {
            dumpUiItems(now);
            ms = -1;
        }
    }

    /* Park the cursor a frame AFTER a release, never on the release frame
       itself: ButtonBehavior only reports pressed if the item is still
       hovered when the button comes up. */
    if(g_park_next) {
        io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
        g_park_next = false;
    }

    if(g_press != nullptr) {
        UiClick &c = *g_press;
        /* HoveredId here is last frame's (NewFrame rotates it after this
           hook), so it is what we aimed at on the press frame. If it is not,
           the window moved or another widget covers the point -- and imgui
           will activate whatever IS there, so say so rather than log a clean
           click. */
        bool failed = false;
        if(ctx->HoveredId != g_press_id) {
            const char *lab = labelOf(ctx->HoveredId);
            failClick(c, now, lab != nullptr
                ? std::string("MISMATCH hovered \"") + lab
                  + "\" at release (the item moved or is covered)"
                : "MISMATCH nothing was hovered at release");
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
        /* A --ui-type only types if its click actually landed: typing goes to
           whatever has keyboard focus, and after a failed click that is not the
           field the case named. */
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
                                  " --ui-list dumps what is)");
                c.done = true;
            }
            continue;
        }
        if(hits.size() > 1) {
            /* Distinct candidates, in draw order: repeats of the same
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
           duplicate press, so pressing now would log a click that never
           reaches imgui. */
        if(io.MouseDown[0]) {
            if(pastDeadline(now, c.at_ms)) {
                failClick(c, now, "blocked (the left button is already down --"
                                  " a --sim-mouse gesture overlaps this click)");
                c.done = true;
            }
            continue;
        }
        const UiItem &hit = *hits[0];
        /* A disabled widget takes the click and does nothing with it, so a case
           that clicks one reads as a clean press and fails three EXPECTs later.
           Refuse here, where the reason is known. */
        if(hit.disabled) {
            failClick(c, now, "disabled (the widget is greyed out -- the gate"
                              " that greys it is what this case should assert)");
            c.done = true;
            continue;
        }
        /* ItemAdd fires before imgui's clip early-out, so an item scrolled out
           of its window still registers -- with a rect that would land the
           click on whatever is drawn there instead. A menu that has not finished
           sizing registers the same way for a frame, which on a loaded machine
           is a frame a click can land on: three docking cases went red only
           during a parallel battery, on a row that is never out of view when
           looked for by hand (#1241). The registry is rebuilt every frame, so a
           zero-area rect is a wait, not a verdict. A row that really is scrolled
           out still fails here, 2.0 s later, with the reason named. */
        if(hit.visible.GetArea() <= 0.0f) {
            if(pastDeadline(now, c.at_ms)) {
                failClick(c, now, "clipped (the item is scrolled out of view)");
                c.done = true;
            } else if(!c.waited) {
                /* Once, so a run that goes red here says whether the wait
                   branch ever fired at all. */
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

    /* Armed only while work remains: the registry allocates per item per
       frame, and a finished test should not pay it. Every --ui-list time is
       spent once it fires, so once the last dump and the last click are done
       imgui stops collecting items for us. (The hook itself stays installed --
       what stops is the item collection it reads, not the callback.) */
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

// The four symbols imgui's test-engine macros reference; all four must link
// when imgui is built with IMGUI_ENABLE_TEST_ENGINE, including Log, which we
// never call.
void ImGuiTestEngineHook_ItemAdd(ImGuiContext *ctx, ImGuiID id, const ImRect &bb,
                                 const ImGuiLastItemData *item_data) {
    if(ctx == nullptr || ctx->CurrentWindow == nullptr) { return; }
    ImGuiWindow *w = ctx->CurrentWindow;
    /* Begin() registers the window itself (id == w->ID, labelled with the
       window's own name) and its title bar. Neither is a widget, and the
       window-root entry would shadow -- and so ambiguise -- a button sharing
       its window's name. */
    if(id == 0 || id == w->ID || id == w->MoveId) { return; }
    UiItem it;
    it.id = id;
    // bb is the NAV rect, which spans a whole table row or tree node for some
    // widgets; the drawn rect is what ButtonBehavior hit-tests.
    it.rect = item_data != nullptr ? item_data->Rect : bb;
    it.visible = it.rect;
    it.visible.ClipWith(w->ClipRect);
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
   BEFORE the call is exact -- asking which item is "last" afterwards is not,
   because BeginCombo returns before its ItemAdd when the window is skipping
   items (leaving LastItemData holding an unrelated widget), and because on the
   frames where it returns true we are standing inside the popup window. */
static ImGuiID comboItemID(const char *label) {
    ImGuiContext *ctx = ImGui::GetCurrentContext();
    if(ctx == nullptr || !ctx->TestEngineHookItems) { return 0; }
    ImGuiWindow *w = ImGui::GetCurrentWindow();
    if(w->SkipItems) { return 0; }
    return w->GetID(label);
}

/* Hand the registry the label imgui never reported. ItemAdd registered this id
   earlier in the same pass with an empty label, and ITEM_INFO fills only an
   empty one, so a widget that did name itself keeps its own name. */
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
    // Before the popup's own items are submitted, while the entry we want is
    // still the newest one for this id.
    labelComboItem(id, label);
    return open;
}

/* Give the registry a row imgui never reported -- the one place that says why the
   combo trick of #251 cannot work here. Text is submitted with ItemAdd(bb, 0): no
   item id, and no IMGUI_TEST_ENGINE_ITEM_INFO anywhere in TextEx
   (imgui_widgets.cpp:161), so there is no label to backfill after the fact. The
   string that was drawn IS the label, and the rect is the one imgui just closed.
   The id stays 0 and text is set, so the row dumps and is never aimed at. */
static void registerTextRow(const char *beg, const char *end) {
    ImGuiContext *ctx = ImGui::GetCurrentContext();
    if(ctx == nullptr || !ctx->TestEngineHookItems) { return; }
    ImGuiWindow *w = ImGui::GetCurrentWindow();
    if(w == nullptr || w->SkipItems) { return; }   // nothing was drawn
    /* The invariant the rect is borrowed on: TextEx closed that item, so it is the
       one imgui holds. If a future wrapper ever registers after some other widget's
       ItemAdd, this says so instead of labelling someone else's rect. */
    assert(ctx->LastItemData.ID == 0);
    UiItem it;
    it.id = 0;
    it.rect = ctx->LastItemData.Rect;
    it.visible = it.rect;
    it.visible.ClipWith(w->ClipRect);
    it.window = w->Name ? w->Name : "";
    it.label.assign(beg, end);
    it.text = true;
    g_filling.push_back(std::move(it));
}

void uiText(const char *fmt, ...) {
    /* Format into imgui's own temp buffer exactly as TextV does, then draw those
       bytes: the row on screen and the registered label are the same text, and
       neither pays for a copy nor inherits a length cap of our own. */
    va_list args;
    va_start(args, fmt);
    const char *beg, *end;
    ImFormatStringToTempBufferV(&beg, &end, fmt, args);
    va_end(args);
    ImGui::TextEx(beg, end);
    registerTextRow(beg, end);
}

void uiTextId(const char *shown, const char *id) {
    /* Two strings, deliberately: what the player reads and what the harness aims at.
       TextEx draws its argument verbatim -- the "##" a widget label hides is painted here
       (imgui_widgets.cpp:191) -- so the id goes into the registry entry alone, and the
       rect stays the drawn text's, which is what the clipping checks in the ui/ cases
       measure (#1022 shipped this wrong: its rows read "Engine (2m)##eng_up" on screen). */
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
    // TextEx takes the bytes straight (no re-formatting, so a '%' in the formatted text is
    // just a character), under the style's own disabled colour.
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);
    ImGui::TextEx(beg, end);
    ImGui::PopStyleColor();
    registerTextRow(beg, end);
}

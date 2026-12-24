// gameui_instruments.cpp -- the instruments that draw themselves, not lists.
// Split out of gameui.cpp (#1464): the flight recorder's chart (trim + playback
// transport), the HSI course card, and the docking approach dial. Each one is a
// window that reads a saved history or a live relative-motion sample.

#include "gameui.h"

#include <algorithm>   // std::max / min / clamp on the needle positions
#include <cmath>       // hypot / isfinite / fmod
#include <cstdio>      // snprintf for every readout string
#include <cstring>
#include <numbers>     // std::numbers::pi, the dial's angles
#include <string>

#include "game.h"        // g.* everywhere: gameui.h only names Game, so this TU asks.
#include "angmath.h"     // acosUnit: the one acos(clamp) spelling (#622)
#include "fmt.h"         // fmt_dist / fmt_time
#include "hsi.h"         // hsi::Read: the heading-and-landing figures the card draws (#1243)
#include "part.h"        // Part: the two vessels the dock dial names
#include "recorder.h"    // RecSample / RecRing / recFmtReading: the chart's channel grammar,
                         // the same rows --rec-log writes (#972).
#include "system.h"      // System: the body the recorder's footer names
#include "uiinput.h"     // uiText / uiCombo: widgets --ui-click can otherwise not name (#251)
#include "uiwins.h"      // W_Recorder / W_Hsi / W_Dock: TAB hides them like any other window
#include "gameui_map.h"  // syncShipView: re-take a stale g.hud.view before the dial samples

#include "../middleware/imgui/imgui.h"
#include "../middleware/implot/implot.h"

#include <glm/glm.hpp>             // the dock dial's relative spin vector
#include <glm/gtc/constants.hpp>   // glm::degrees

/* The flight recorder's window (#972): the player's half of telemetry -- the flight just
   flown, read as a profile. Anchors on the map: BottomLeft is taken, so the graph runs to
   its right along the bottom. */

/* Each visible channel stretched onto its OWN min..max, which is what lets one graph carry
   channels decades apart in units; nothing on the axis turns 0.7 back into kPa. The ring's
   samples cannot be plotted where they lie, hence a getter rather than a strided PlotLine --
   no second buffer to drift from the trace, recorder.h's whole rule. */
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

/* Where a left press went down inside the graph, and how far the pointer has strayed since,
   so a release can tell a click (pin the readout) from the start of a pan. Frame-local. */
static bool gRecPress = false;
static ImVec2 gRecPressPos = ImVec2(0.0f, 0.0f);
static float gRecWander = 0.0f;   // squared px, so no sqrt in the frame loop

/* One fixed colour per channel index (#990): ImPlot picks a line's colour by ITEM CREATION
   ORDER, so toggling a channel off and back on would reappear in a different hue. Hues step
   by the golden ratio so table neighbours never land next to each other. */
static ImVec4 recChanColor(int i) {
    float r = 0.0f, g = 0.0f, b = 0.0f;
    ImGui::ColorConvertHSVtoRGB(std::fmod(i * 0.618034f, 1.0f), 0.62f, 0.92f, r, g, b);
    return ImVec4(r, g, b, 1.0f);
}

/* The [recwin] pin line: the visible channels only, through the same formatter the drawn rows
   use, so the log and the picture report one number per sample -- a test can EXPECT exactly
   what a pilot sees. */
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
        /* The default channel set lives in recorder.h beside the channel names, so the table
           stays the one place that knows what a graph means. Session state, not save state. */
        if(!hud.rec_seeded) {
            for(int i = 0; i < kRecNumCh; i++) { hud.rec_chan[i] = kRecChans[i].dflt; }
            hud.rec_seeded = true;
        }

        /* What the ring holds, computed once for the frame: the runs the plot draws and the chapter
           marks over them. Asked before the controls because the Pause print reports the marks too. */
        int idx[2], len[2];
        const int nspans = ring.spans(idx, len);
        double stage_xs[kRecMarkMax], seam_xs[kRecMarkMax];
        const int nstage = recMarks(ring, false, stage_xs, kRecMarkMax);
        const int nseam = recMarks(ring, true, seam_xs, kRecMarkMax);

        if(ImGui::Button("Start")) {
            ring.clear();
            hud.rec_pinned = false;    // a fresh recording has nothing to hold still
            /* Re-arms the run-clock baseline the RING samples carry, not what the graph counts
               (plot x is RecPoint::sim_t): Start empties history without restarting the clock. */
            g.rec.ring_armed = false;
            g.rec.paused = false;
            printf("[recwin] start\n");
        }
        ImGui::SameLine();
        /* Greyed until there is something to hold. The recorder starts held (Recorder::paused),
           so the first move in this window is Start; a control that only appears once it is
           useful could not be found when it was not. */
        ImGui::BeginDisabled(ring.count == 0);
        if(ImGui::Button(g.rec.paused ? "Resume" : "Pause")) {
            g.rec.paused = !g.rec.paused;
            /* n=/span= because "the hold froze the ring" is a claim about how much flight the
               picture keeps; span= in MISSION seconds is the only place the plot's x gets pinned. */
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
        // Fit only has meaning because the auto-fit below exists: this takes the view back.
        if(ImGui::Button("Fit")) { hud.rec_fit = true; printf("[recwin] fit=on\n"); }
        ImGui::SameLine();
        /* Greyed unless something is pinned, for the same reason Pause is: the pin cannot be
           released by clicking the graph again -- implot's x range moves under the cursor. */
        ImGui::BeginDisabled(!hud.rec_pinned);
        if(ImGui::Button("Unpin")) {
            hud.rec_pinned = false;
            printf("[recwin] unpin\n");
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        /* Whose flight this is: the ring follows the active hull and empties on selection change.
           The clause after it is needed because both axes are undecorated to buy plot. */
        ImGui::TextDisabled("%s: each line on its own min..max",
                            simWorld().ship ? simWorld().ship->name.c_str() : "(no hull)");

        /* Thirteen toggles are wider than the window, and SameLine draws past the right edge
           without complaining -- so the row is broken by hand against the measured width. The
           label is the channel KEY, so legend, trace column and toggle cannot drift; units are
           nowhere on this window. SameLine can only break a row early -- never overlap two boxes. */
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
            /* Frame rect measured BEFORE BeginPlot: after it the cursor sits below the reserved
               area. Saved for the NEXT frame's gesture test, which has to run ahead of the axis
               setup -- any ImPlot query calls SetupLock. */
            ImVec2 fr0 = ImGui::GetCursorScreenPos();
            ImVec2 frs = ImGui::GetContentRegionAvail();
            gRecFrameMin = fr0;
            gRecFrameMax = ImVec2(fr0.x + frs.x, fr0.y + frs.y);
            if(ImPlot::BeginPlot("##rec", ImVec2(-1.0f, -1.0f), ImPlotFlags_NoMenus)) {
                /* The pilot took the view: scroll or drag, not any press. Asked BEFORE the limits
                   below: pinning them with ImPlotCond_Always in the same frame swallows the
                   gesture, so a pinned axis refuses the wheel. Fit hands follow back. */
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
                /* No axis labels, ticks or grid lines: an axis that reserves no gutter gives the
                   plot the whole frame, and the only vertical lines here should be the chapter
                   marks below. NoMenus: a right-click menu writes axis.Flags directly and SetupAxis
                   only rewrites flags that differ, so a menu choice would stick for the session. */
                ImPlot::SetupAxis(ImAxis_X1, nullptr, ImPlotAxisFlags_NoDecorations |
                                                         ImPlotAxisFlags_NoMenus);
                /* x spans the flight the ring holds, asked for EVERY frame: implot fits an axis
                   once (CanInitFit), so a live recorder otherwise locks onto the window-open ring. */
                if(hud.rec_fit) {
                    double t0 = 0.0, t1 = 0.0;
                    recTimeExtent(ring, &t0, &t1);
                    const double pad = (t1 - t0) * kRecMargin;
                    ImPlot::SetupAxisLimits(ImAxis_X1, t0 - pad, t1 + pad,
                                            ImPlotCond_Always);
                }
                /* The y limits stay pinned even with the axis hidden: they ARE the normalisation. */
                ImPlot::SetupAxis(ImAxis_Y1, nullptr, ImPlotAxisFlags_NoDecorations |
                                                         ImPlotAxisFlags_NoMenus);
                ImPlot::SetupAxisLimits(ImAxis_Y1, -kRecMargin, 1.0 + kRecMargin,
                                        ImPlotCond_Always);
                /* South: an East legend eats the plot's width. NoButtons: the checkboxes above are
                   the toggles -- a second way to hide a line is how a legend disagrees. */
                ImPlot::SetupLegend(ImPlotLocation_South, ImPlotLegendFlags_NoButtons);
                /* Which channels got a line this frame: a channel that drew nothing gets a dimmed
                   readout row -- a hue with nothing under it is how a swatch argues with the graph. */
                bool drew[kRecNumCh] = {};
                for(int i = 0; i < kRecNumCh; i++) {
                    if(!hud.rec_chan[i]) { continue; }
                    double mn = 0.0, mx = 0.0;
                    int nread = 0;
                    recExtent(ring, kRecChans[i].get, &mn, &mx, &nread);
                    if(nread == 0) {
                        /* No line to fake: an all-dash channel has no range, so a flat line would
                           claim a reading the file cannot back up. Counted and said under the plot. */
                        nempty++;
                        continue;
                    }
                    /* The KEY verbatim: ImPlot hashes the whole label, so a label carrying min..max
                       made a NEW item every frame -- hue change mid-flight, item pool growing
                       forever. Same label on both runs of a wrapped ring gives one colour and ONE
                       legend row, but does not join them geometrically. */
                    RecNorm norm;
                    norm.get = kRecChans[i].get;
                    norm.mn = mn;
                    const double range = mx - mn;
                    // A flat channel has no range to divide by; it draws across the middle.
                    norm.lo = range > 0.0 ? 0.0 : 0.5;
                    norm.k = range > 0.0 ? 1.0 / range : 0.0;
                    ImPlotSpec spec;
                    /* Pinned to the channel's index, not implot's creation order, so
                       toggle, legend, line and readout stay one colour. */
                    spec.LineColor = recChanColor(i);
                    /* NO SkipNaN -- that is the flag which BRIDGES a dash. Without it both segments
                       touching a NaN sample are invisible; SkipNaN instead joins the neighbours
                       across the "-" the file prints. An Inf sample is invisible the same way but
                       cannot bridge. */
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
                /* #990: the numbers. Neither axis nor a label can carry them, so a value belongs to
                   a SAMPLE: point at the graph and the window prints that sample's own readings via
                   recFmtReading (dash and all). A click pins them; ImPlot's hover text speaks in
                   axis units, useless on a 0..1 y axis. */
                /* NOT ImPlot::IsPlotHovered(): SetupFinish computes it after items are submitted, so
                   mid-plot it reads LAST frame; the frame rect above IS current.
                   AllowWhenBlockedByActiveItem: implot makes the plot rect the active item while
                   held, and the plain call refuses that. */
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
                        /* A click parks the pin on the sample under the pointer, even over an
                           existing pin: once a drag parked the VIEW, implot's x range moves under
                           the cursor between frames, so the same pixel is not the same sample
                           twice (#1006). */
                        hud.rec_pinned = true;
                        hud.rec_pin = ring.at(hit).sim_t;
                        recPrintPin(ring, hit, hud.rec_chan);
                    }
                }
                /* A press whose release this block never saw (window hidden, last channel toggled
                   off, ring emptied) must not survive to pin on a later, unrelated release. */
                if(!ImGui::IsMouseDown(ImGuiMouseButton_Left)) { gRecPress = false; }
                int sel = -1;
                if(hud.rec_pinned) {
                    sel = recNearSample(ring, hud.rec_pin);
                    /* The ring rolls: the pinned sample ages out and recNearSample would hand back
                       the OLDEST sample, so the readout would change by itself. The pin is a copy
                       of the sample's sim_t, so any mismatch means it is gone. */
                    if(sel < 0 || ring.at(sel).sim_t != hud.rec_pin) {
                        hud.rec_pinned = false;
                        sel = -1;
                        printf("[recwin] unpin aged_out\n");
                    }
                } else if(overPlot) {
                    // Clamped to the nearest sample: the head prints the SAMPLE's time, not the pointer's.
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
                    /* Rows packed in table order so the channel travels WITH its row: drawing off
                       the channel index would read unfilled slots whenever channels are off. */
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
                    /* Columns: thirteen rows do not fit the plot's height; at most three. perCol
                       CAPS rows per column, not just column count: dividing by ncol alone makes
                       `shown` always equal `rows`, and spilled text lands over the window's notes
                       -- implot's clip rect is not pushed until EndPlot. */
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
            // The ring rolls: a graph that keeps looking continuous while samples age out is a lie.
            if(ring.count >= RecRing::Cap) {
                ImGui::TextDisabled("(the ring is full: the oldest samples age out)");
            }
        }
        /* Printed once when the window appears: a test has something to EXPECT without
           flooding the log at frame rate. */
        if(ImGui::IsWindowAppearing()) {
            const double span = ring.count > 1
                              ? ring.at(ring.count - 1).sim_t - ring.at(0).sim_t : 0.0;
            /* at=/size=: the anchor is invisible from a widget list -- a lost anchor silently
               becomes a centred window, and the only sign is the graph covering the map. */
            const ImVec2 wp = ImGui::GetWindowPos();
            const ImVec2 ws = ImGui::GetWindowSize();
            printf("[recwin] samples=%d span=%.0fs chans=%d marks=%d+%d at=%.0f,%.0f size=%.0f,%.0f%s%s\n",
                   ring.count, span, nvis, nstage, nseam, wp.x, wp.y, ws.x, ws.y,
                   g.rec.paused ? " paused" : "",
                   ring.count >= RecRing::Cap ? " rolling:oldest_dropped" : "");
        }
    });
}

/* The docking panel's verdict token and sentence are ONE table on Vehicle (next to the
   DockSit enum): --dockhud-log names the same refusal, and one table keeps [dockwin]'s and
   [dockhud]'s why= the same word. The static_assert stops compiling on a new enumerator. */

/* Wall seconds, not sim seconds: a gauge a pilot reads would not go quiet at 100x.
   Same 2 Hz cadence as the part windows (kReadSec, #734). */
static constexpr double kDockReadSec = 0.5;

/* The largest square a window can hold for a figure that IS the panel: min of half the
   content width and half the height left after `linesBelow` rows. Floor in font units; below
   it the figure overflows and imgui gives a scrollbar instead of a smudge. */
static float instrumentRadius(float linesBelow) {
    const ImGuiStyle &st = ImGui::GetStyle();
    const float availW = ImGui::GetWindowWidth() - 2.0f * st.WindowPadding.x;
    const float lineH = ImGui::GetTextLineHeight() + st.ItemSpacing.y;
    const float roomH = ImGui::GetWindowHeight() - ImGui::GetCursorPosY()
                      - 2.0f * st.WindowPadding.y - linesBelow * lineH;
    return std::max(1.5f * ImGui::GetFontSize(), std::min(0.5f * availW, 0.5f * roomH));
}

/* One ring, one quantity's scale, mapped onto 0..1 of the dial radius. Log: the approach spans
   decades, and a linear axis cannot show the last metre and the first kilometre at once.
   `floorV` sits at the centre; at or below it the marker is simply at the centre. */
static float dialU(double value, double floorV, double decades) {
    if(value <= floorV) { return 0.0f; }
    return (float)std::min(1.0, std::log10(value / floorV) / decades);
}

/* A dashed ring (#1046). ImDrawList has no dash pattern, so this is N arcs and N gaps, and the
   count follows the CIRCUMFERENCE: at the dial's minimum radius a fixed 24 dashes reads as one
   smudged circle -- the ambiguity the dashes exist to remove. */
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

/* The approach dial (#1026): one radial grid, four quarter-radii rings, three quantities read
   off those radii. Log for the metre and m/s rulers, linear for the angle. Rulers pinned to the
   GATES, not round numbers (#1152), so the grid cannot creep under the pilot. Gate circles:
   DASHED = degree ruler, SOLID = metre ruler (#1046). Marker radius = the true magnitude the
   gate compares, BEARING = the keys' projection. A drawing, not a widget: --ui-click cannot
   reach it, which is why the same figures go into the [dockwin] line. */
static void dockApproachDial(const Vehicle::DockRead &r) {
    // Two rows of text stay under the ring: the closing speed and its clear air.
    const float R = instrumentRadius(2.0f);
    ImGui::SetCursorPosX((ImGui::GetWindowWidth() - 2.0f * R) * 0.5f);
    ImGui::Dummy(ImVec2(2.0f * R, 2.0f * R));
    const ImVec2 o = ImGui::GetItemRectMin();
    const ImVec2 c(o.x + R, o.y + R);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    // Hairlines: a stroke scaled from the radius is a rope that hides the markers it frames.
    const float lw = 1.0f;
    const double kc = Vehicle::kDockAlign;
    const double coneRad = acosUnit(kc);
    /* Rulers pinned to the gates (#1152): the metre ruler's floor is 1/20 of THIS pair's capture
       distance, the drift rim is kDockMaxV -- the outer ring IS the speed gate. */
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
    // The centre cross runs to the rim: it is the zero every marker is measured against.
    dl->AddLine(ImVec2(c.x - R, c.y), ImVec2(c.x + R, c.y), faintCol, lw);
    dl->AddLine(ImVec2(c.x, c.y - R), ImVec2(c.x, c.y + R), faintCol, lw);
    /* The gate halves compared with the gate's OWN operator (axisCos >= kDockAlign, vehicle.cpp),
       not an acos round trip -- that can land on the far side of the constant in the last bits. */
    const bool openA = r.axisCosA >= Vehicle::kDockAlign;
    const bool openB = r.axisCosB >= Vehicle::kDockAlign;
    // Their half of the gate, on the metre scale, floating at range*sin(kDockAlign).
    const double coneM = r.portRange * std::sin(coneRad);
    const float coneRU = std::min(1.0f, dialU(coneM, mFloor, mDecades));
    // Two pixels of floor: below ~5.7 cm a radius-0 circle would erase the cue when it matters most.
    dl->AddCircle(c, std::max(2.0f, R * coneRU), openB ? openCol : shutCol, 64, lw);
    // My half of the gate, on the degree scale -- the dashed one, so the ruler a
    // circle belongs to is readable without a legend (the two cross at ~0.32 m).
    const float gateU = std::min(1.0f, (float)(coneRad / topRad));
    drawDashRing(dl, c, R * gateU, openA ? openCol : shutCol, lw);
    /* The distance gate: a ring at THIS pair's captureRange on the metre ruler. Careful:
       captureRange is the gap BETWEEN FACES (along-path), while this ruler measures distance OFF
       the path -- the ring is a marked threshold, not a boundary. */
    dl->AddCircle(c, R * dialU(r.captureRange, mFloor, mDecades),
                  r.shutGap ? shutCol : openCol, 64, lw);
    /* Marker RADIUS from the quantity each gate half compares, NOT hypot of the key projections:
       a marker on the projection can sit dead centred while its gate is shut. Where the
       projection collapses while the error does not, draw a 12-segment ring at the error's radius
       -- the error has no reachable bearing. Marker positions: +x screen = RcsRight, -y = RcsUp. */
    const double offTrue = r.portRange * std::sin(acosUnit(r.axisCosB));   // == |off|
    const double turnTrue = acosUnit(r.axisCosA);
    const double offProj = std::hypot(r.pushRight, r.pushUp);
    const double turnProj = std::hypot(r.turnYaw, r.turnPitch);
    const float pu = dialU(offTrue, mFloor, mDecades);
    const float tu = std::min(1.0f, (float)(turnTrue / topRad));
    /* Big markers so a sub-metre move reads at a glance. Each keeps ONE colour with the gate
       state in the circles; red is this panel's shut colour, deliberately NOT the reference's
       "white inside the cone" (#1026). */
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
    /* The velocity arrow: length on a scale whose RIM is kDockMaxV -- an arrow reaching the outer
       ring is already refused by the speed gate. Unlike the markers it IS the projection, on
       purpose. Drawn LAST, over the centre crosshair. */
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

/* A point on the card. `relDeg` is a compass bearing already turned by the card's rotation --
   callers pass `bearing - heading`, so the top of the card is the nose. Screen y runs DOWN, so
   0 deg is up: x = sin, y = -cos. Flip that and every number stays right while the card shows
   east on the wrong side -- hence the [hsi] line logs resolved POINTS. */
static ImVec2 hsiAt(const ImVec2 &c, float rad, double relDeg, double frac) {
    const double a = relDeg * (std::numbers::pi / 180.0);
    return ImVec2(c.x + rad * (float)frac * (float)std::sin(a),
                  c.y - rad * (float)frac * (float)std::cos(a));
}

/* Bank pointer travel cap, deg. Past it the pointer pins: a full-circle pointer would sit back
   on the index at 360 and read as wings level. Scale is ruled to 60; 70 leaves travel past the last tick. */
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
       this axis abreast first (every shipped runway is 2000 m) -- but the term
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
                    && fmt_cal_eta(cal, simWorld().time, eta, kEtaMaxClockDays, etaTxt,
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
    const hsi::Read h = hsi::situation(a, nav, simWorld().time);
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
    const double readNow = (double)g.logClockMs() * 0.001;  // ticks under --sim-steps
    if(g.args.hsi_log
       && readNow >= g.hud.hsi_next_read
       && ImGui::GetWindowSize().x > 64.0f) {
        g.hud.hsi_next_read = readNow + kDockReadSec;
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
               simWorld().time);
    }
}

void drawUIHsi(Game &g) {
    drawWin(g, W_Hsi, [&] {
        Vehicle *a = simWorld().ship;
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
        Vehicle *a = simWorld().ship;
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
        const double readAt = (double)g.logClockMs() * 0.001;  // ticks under --sim-steps
        if(g.args.dock_log
           && readAt >= g.hud.dock_next_read
           && ImGui::GetWindowSize().x > 64.0f) {
            g.hud.dock_next_read = readAt + kDockReadSec;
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

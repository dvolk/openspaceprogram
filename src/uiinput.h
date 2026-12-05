// uiinput.h -- synthetic imgui interaction for the e2e tests: click a widget
// by its "Window/Label" path, or wheel-scroll a named window/item, instead of
// by window pixels (see --ui-click / --ui-scroll).

#pragma once

#include <imgui.h>   // ImGuiComboFlags

struct Game;

/* Arm the synthetic input while --ui-click / --ui-scroll / --ui-list work
   remains. Clicks resolve on the items the PRECEDING imgui pass drew;
   everything queues through imgui's own input path, so widgets activate via
   normal hit-testing. */
void emit_ui_input(Game &g);

/* imgui never tells the test-engine hooks what a combo is called (BeginCombo
   emits no ITEM_INFO), so a combo registers under an empty name and
   --ui-click cannot reach it (#251). These wrappers register the label; use
   them for EVERY combo so new ones are addressable by construction. */
bool uiCombo(const char *label, int *current,
             const char *items_separated_by_zeros);
bool uiCombo(const char *label, int *current, const char *const *items, int count);
bool uiBeginCombo(const char *label, const char *preview_value,
                  ImGuiComboFlags flags = 0);

/* A readout row, for the harness as much as the player: --ui-list can dump it
   and an e2e EXPECT can read the value the player sees (#601). Contract: one
   line of text, and never a click target -- a case aimed at one fails like a
   missing button. Convert only rows a test should read; leave the rest Text. */
void uiText(const char *fmt, ...) IM_FMTARGS(1);

/* The same row in the disabled colour: ImGui::TextDisabled registers nothing,
   and a number the harness cannot see quietly stops being true (#601, #741). */
void uiTextDisabled(const char *fmt, ...) IM_FMTARGS(1);

/* A row that needs an id the player must not see: imgui hides the "##" tail of
   a WIDGET label, but TextEx renders it verbatim, so uiText("%s##%s") would put
   the id on screen. Draws `shown`, registers "<shown>##<id>". Never a click
   target. */
void uiTextId(const char *shown, const char *id);

/* Which imgui window would take a click at this pixel, or nullptr when the 3D
   view under it would. Calls FindHoveredWindowEx itself, so imgui's padding,
   z-order and flag exemptions cannot drift. While any popup is open it names
   the top popup (no world pixel is clickable then). Runs before the frame's
   imgui pass: it reports the previous frame's layout. */
const char *uiWindowAtPixel(int px, int py);

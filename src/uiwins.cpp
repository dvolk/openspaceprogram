// The window table: one WinDef per imgui window (layout + scene membership).

#include "uiwins.h"

#include <algorithm>   // std::max

#include "game.h"    // Game
#include "scene.h"   // curScene

/* Designated array initializers ([W_Orbital] = ...) so an entry cannot drift
   from its enum value. C++20 standardises them for aggregates but not array
   indices, hence the -Wpedantic suppression. */

// The map is 2:1 equirectangular and fills the content width (gameui.cpp), so the
// window's height is fully determined by its width: chrome + the map. Locking the
// height here (not just a floor) keeps the window on the map's ratio -- dragging the
// width stretches the height, and there is never dead space below the captions. The
// chrome count below mirrors the body's rows -- keep in sync.
static void surfaceMapSize(ImGuiSizeCallbackData *d) {
    const ImGuiStyle &s = ImGui::GetStyle();
    const float frame = ImGui::GetFrameHeight();   // a framed row (the title bar too)
    const float text = ImGui::GetTextLineHeight();
    const float isp = s.ItemSpacing.y;
    const float map_h =
        std::max(0.0f, d->DesiredSize.x - 2.0f * s.WindowPadding.x) * 0.5f;
    d->DesiredSize.y = s.WindowPadding.y * 2.0f
        + frame                // title bar
        + 3.0f * (frame + isp) // body combo + button row + checkbox row
        + (map_h + isp)        // the map itself
        + (text + isp);        // caption row: cursor readout
}

/* A content-fit window is exactly as tall as its content, so a list longer than
   the screen keeps its lower rows off the viewport for good: imgui never draws
   them, the window has no scroll range to bring them back, and --ui-click
   faithfully answers "not found" for a widget no player can see either. Measured
   at 1920x1080, ui_scale 1.0: the Controls window -- 63 rebind rows when this was
   measured, 66 slots since #1148 -- registers only 41 of them, losing its Camera and
   EVA groups and its Save/Back buttons; at the
   ui_scale 1.4 a saved settings.json can carry, the Settings window clips four
   rows including its own Save/Back -- and at 2.0 it loses the very DPI slider
   that would undo it.
   This callback is a MAXIMUM, so it only bites on a window that has a height of
   its own: imgui never runs the size-constraint pass for an AlwaysAutoResize
   window, which is what a window without opts.initial_size gets for its first
   frame (src/ui.h:263-269). The entries below pair a bounded initial_size with
   this cap, which is what turns the overflow into a scrollbar. */
static void capToWorkArea(ImGuiSizeCallbackData *d) {
    const ImGuiViewport *vp = ImGui::GetMainViewport();
    const float margin = ui::Manager::Get().margin.y;
    const float cap = vp->WorkSize.y - 2.0f * margin;
    if(d->DesiredSize.y > cap) { d->DesiredSize.y = cap; }
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
const WinDef kWins[W_Count] = {
    // --- shared across scenes ---------------------------------------------
    /* Opened from the title / hub menu and nowhere else: the game-level menu
       belongs to the hub, so no other scene gets a route to these three --
       mid-flight saving is F5/F9, and from the VAB or the tracking station you
       go to the hub (#378). inList stays false so the Windows panel cannot
       become a second menu. */
    [W_Settings] = {
        .name = "Settings", .label = "Settings",
        /* A bounded height, not content-fit: the Settings list is ~955px tall at
           ui_scale 1.0 and ~1330px at 1.4, so content-fit makes the window taller
           than the viewport, which leaves imgui no scroll range -- the DPI slider
           and Save/Back stop being drawn and stop being scrollable (#116's
           one-way door). 1000px fits the 1.0 content outright, and capToWorkArea
           keeps it inside the work area at any DPI. */
        .opts = { .slot = ui::Slot::BottomCenter,
                  .initial_size = ImVec2(600.0f, 1000.0f),
                  .size_cb = &capToWorkArea, .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Controls] = {
        .name = "Controls", .label = "Controls",
        // 66 slot rows, ~1760px of content measured at 1920x1080 (38 rows fit on
        // screen at rest): content-fit would push the Camera/EVA groups and the Save
        // button below the viewport, unreachable and unscrollable. Bounded + capped, so
        // the wheel brings them back -- it takes ~15 notches, since the wheel steps
        // ~68px here, which is why a case scrolling to the last row asks for a lot.
        .opts = { .slot = ui::Slot::BottomCenter,
                  .initial_size = ImVec2(600.0f, 1000.0f),
                  .size_cb = &capToWorkArea, .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Debug] = {
        .name = "Game Debug", .label = "Game Debug",
        /* Was content-fit until the aero readout moved in from Telemetry (#1388) and put the
           content past one screen. A content-fit window has no height of its own, so imgui
           skips the size-constraint pass for it and, further out, the scroll range too
           (#116's one-way door) -- hence the Settings/Controls pairing. Content is ~700px at
           reference DPI, so 760 fits it at ui_scale 1.0; measured at rest, 0 clipped at 1080/
           800/700, 6 folded at 600 (ScrollMaxY 111), 11 at 500, all reachable on the wheel
           (flight/1388-d). Width is not free either: a bounded frame cuts text a content-fit
           window had room for, and --ui-list does NOT flag that cut -- the row's rect runs past
           the frame with no `clipped` tag (#1391). The widest measured row is the gimbal torque
           line (heavy_asp: right edge x=1295 from content x0=708, ~590px), hence 620. */
        .opts = { .slot = ui::Slot::TopCenter, .initial_size = ImVec2(620.0f, 760.0f),
                  .size_cb = &capToWorkArea, .closable = true,
                  .default_open = false },
        // F1: the diagnostics overlay AND the dev-only options (save.h roots).
        // In every scene set: the options it holds (load a fixture save) are
        // needed before a game exists, and its readouts skip a missing ship.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Telemetry] = {
        .name = "Telemetry", .label = "Telemetry",
        // 2x2 grid of plots: each cell is ~half this width. Sized for the grid and nothing
        // else (#1388): the aero text that used to hang under it is in Game Debug now.
        // capToWorkArea earns its keep on #116's door, not on the title bar: at a 500-high
        // viewport an uncapped 620 leaves the series combos clipped AND the window has no
        // scroll range to bring them back, while capped they sit inside a scrollable frame.
        // (imgui clamps an over-tall window's position itself, so the title bar is not the
        // failure mode -- it slid up 18px at 600 rather than off the top.)
        // MiddleLeft is a fallback, not where this lands: closed-by-default, unfixed and
        // unanchored, ui.h:259-263 re-slots it to Center (measured x=528, overlapping nothing).
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(880.0f, 620.0f),
                  .size_cb = &capToWorkArea,
                  .closable = true, .default_open = false },
        // F2: flight overlay.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_SaveLoad] = {
        .name = "Save/Load", .label = "Save / Load",
        // 380 -> 646 (2026_11_05 UI pass): the sheet's first row is the one sentence
        // that says what the window does, and at 380 px it wrapped into three.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(646.0f, 360.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },

    // --- flight ----------------------------------------------------------
    [W_Hud] = {
        .name = "HUD", .label = "Top HUD",
        // Docked panel: fixed chrome; still re-fits on a relayout (F10).
        // Open by default: the only place the calendar clock is drawn in flight.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true,
                  .default_open = true, .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Windows] = {
        .name = "Windows", .label = "Windows",
        .opts = { .slot = ui::Slot::MiddleRight, .fixed = true, .closable = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        // Chrome: this IS the panel, so no row for itself. TAB still hides it.
        .role = WinRole::Chrome, .inList = false,
    },
    [W_Orbital] = {
        .name = "Orbital", .label = "Orbit Info",
        .opts = { .slot = ui::Slot::TopLeft, .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Surface] = {
        .name = "Surface", .label = "Surface Info",
        .opts = { .slot = ui::Slot::TopLeft, .right_of = "Orbital", .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Resources] = {
        .name = "Resources", .label = "Resources",
        // Bars have no width of their own: pin to a 7-resource column
        // (fixed_width is in font-size units, so it tracks DPI).
        .opts = { .slot = ui::Slot::TopRight, .fixed_width = 2.0f * 7.0f,
                  .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_OrbitalMap] = {
        .name = "Orbital Map", .label = "Orbit Map",
        .opts = { .slot = ui::Slot::BottomLeft, .initial_size = ImVec2(480.0f, 480.0f),
                  .closable = true },   // the map fills the window
        .role = WinRole::Persistent, .inList = true,
    },
    [W_SurfaceMap] = {
        .name = "Surface Map", .label = "Surface Map",
        // Height is locked to the width by surfaceMapSize (2:1 map + chrome), so the
        // initial y below is only a seed -- it gets overridden. Keep the width here.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(520.0f, 382.0f),
                  .size_cb = &surfaceMapSize,
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_VesselInfo] = {
        .name = "Vessel Info", .label = "Vessel Info",
        .opts = { .slot = ui::Slot::BottomRight, .closable = true },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Systems] = {
        .name = "Systems", .label = "Systems",
        // #649: state and switches -- what is on, what it costs, what is refusing, and
        // what flipping a switch would give up. The per-axis actuator figures the hull can
        // spend RIGHT NOW live in the Game Debug window (2026_11_05 UI pass), so the three
        // flight windows answer different questions instead of duplicating: Vessel Info
        // says whether the hull is turning, Game Debug says what each channel is worth and
        // what it spent, this one says what is on and what it bills. Closed by default: it
        // is a panel you consult, not an instrument you scan, and it will only grow (RCS,
        // and the EC story #652 wants to tell). It was open by default for #646's sake --
        // the electrical balance used to live only on the Game Debug overlay, where a
        // player who never pressed F1 saw nothing but the EC bar in Resources draining. If
        // #652 ends up being told through these rows, that default is worth revisiting
        // against that ticket rather than against the general rule.
        .opts = { .slot = ui::Slot::BottomRight, .left_of = "Vessel Info",
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_ShipList] = {
        .name = "Ship List", .label = "Ship List",
        .opts = { .slot = ui::Slot::TopCenter, .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Autopilot] = {
        .name = "Autopilot", .label = "Autopilot",
        .opts = { .slot = ui::Slot::Center, .left_of = "Windows", .closable = true,
                  .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Guidance] = {
        // The mission side of the autopilot: what to ask for, Go/Cancel, and what
        // the flying mission is doing about it (#612). Named Guidance rather
        // than Autopilot because that word already means the slew holds above.
        .name = "Guidance", .label = "Guidance",
        // Anchored left of the Autopilot window that owns it, and content-fit on
        // first layout: the readout rows come and go with the mission, and a
        // pinned height would fold the fields under a scrollbar. The type
        // sections are padded to one height so switching type is not a layout
        // event (gameui.cpp, #612).
        .opts = { .slot = ui::Slot::Center, .left_of = "Autopilot",
                  .closable = true, .default_open = false },
        // No Windows-panel row: the Autopilot window's checkbox is the route in,
        // as the Target window's is for Porkchop.
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Target] = {
        // Named for what it selects, not for what it computes: a target is
        // also just something to look at (its orbit on the map, its plane as
        // one of the map's planes), and the plan itself is opt-in.
        .name = "Target", .label = "Target",
        // Not auto-fit: stays where the user puts it as the solution appears.
        // 350 -> 328: manual ToF used to echo its own line under the slider,
        // and that row is ~22 px at the 14 px default font.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(420.0f, 328.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Porkchop] = {
        .name = "Porkchop", .label = "Porkchop",
        // initial_size fits the full heatmap so the image is not clipped.
        .opts = { .slot = ui::Slot::Center, .initial_size = ImVec2(480.0f, 700.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Recorder] = {
        // The flight recorder's history (#972): one graph over the samples the trace
        // already writes, for READING a flight -- where an ascent went through max-q,
        // where the losses went, when the hull changed size. Telemetry stays
        // debug-only, so this is the window a player opens.
        /* Along the bottom, because the readouts a pilot needs stay above it:
           BottomLeft is the map and BottomRight is Vessel Info/Systems, so the graph
           runs between them. right_of is not decoration -- ui::Window CENTRES a
           window that is closed by default and has no anchor (ui.h), so the slot
           below would be a lie the first time anyone opened this. A closed anchor
           costs nothing: ui::Manager leaves the slot placement standing then.
           560 wide is what that gap actually measures on a 1280x720 screen: the map
           ends near x=488 and Vessel Info begins near x=1090, so 640 would have
           crossed onto the readouts. Drawn after drawUIMap, which is what makes the
           anchor real rather than a hope. */
        .name = "Recorder", .label = "Recorder",
        .opts = { .slot = ui::Slot::BottomCenter, .right_of = "Orbital Map",
                  .initial_size = ImVec2(560.0f, 340.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = true,
    },
    [W_Dock] = {
        /* The docking panel (#1026): an approach dial. Docking in this game is a
           third-person camera and nothing else, so the player is lining two 20 m hulls up
           by eye against limits nobody tells them (the ticket). The ring IS one of those
           limits drawn -- the axis cone -- and the one figure that has no picture, the
           speed the ports close at, is printed under it.
           TopRight, under the resource bars: the map owns BottomLeft, the recorder
           BottomCenter and the flight readouts TopLeft, and a docking panel is read in
           glances while the pilot watches the target -- it must not sit over the middle
           of the view.
           A declared size rather than a content fit: the fit is ONE-SHOT (ui.h:264-268),
           so it sizes the window to whatever rows happened to be up the frame it appears.
           Measured early on: opened while the target was still on the rails it fitted to
           three text rows (364x122), and when the target woke the rest arrived below the
           fold -- the panel the player clicked for, hidden. So the size is declared, and
           instrumentRadius(2.0f) (gameui.cpp) makes the ring whatever square that leaves: at
           451x470 the radius is ~200 px, and resizing the window scales the instrument
           rather than revealing it. 470 also keeps the panel inside a 720-tall screen
           below its anchor (measured y=144).
           Closed by default: with no port armed there is nothing to draw.
           Not in the Windows panel (#1253): its checkbox is the TARGET window's, next to
           the Porkchop one, because the panel answers about the target this hull is
           closing on -- the same reason a porkchop grid's switch lives there and not in
           the hub. */
        /* Named "Docking" again (#1253). #1243 renamed this "Dock/HLS" because the
           heading-and-landing readout had moved into it, on the argument that one
           window answering "what am I aiming at" beats two the player has to know the
           difference between. That held while the readout was six lines of text. It
           stopped holding once the readout wanted to BE an instrument: a compass card
           cannot share the square the approach dial already spent, and a panel that
           silently turns into a different instrument when the target changes is the
           kind of thing a player has to be told twice. So: two windows, two names, two
           checkboxes, and each one says in words when its own instrument has nothing to
           draw. "Docking" is the name it had before #1243. */
        .name = "Docking", .label = "Docking",
        .opts = { .slot = ui::Slot::TopRight, .below = "Resources",
                  .initial_size = ImVec2(451.0f, 470.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_Hsi] = {
        /* The heading-and-landing window (#1243), on its own since #1253: until the
           split it took over the Docking panel whenever the target stood on the ground.
           A ground site is picked where every other target is picked -- the TARGET
           window's dropdown -- and this window is where the approach to it is read.
           TopLeft under the Surface readouts, in the column the flight instruments
           already own: TopLeft is Orbital with Surface beside it, TopRight is Resources
           and Docking, BottomLeft the Orbital Map, BottomCenter the Recorder,
           BottomRight Vessel Info/Systems, Center Target/Autopilot/Guidance/Porkchop,
           MiddleRight the Windows panel. MiddleLeft was the first guess here and is
           wrong: measured at 1920x1080 a 340x420 window there lands at 790,330 --
           squarely over the Target window, whose own combo sits at 758,404. The two
           windows you use together, pick the strip and read the approach, cannot cover
           each other, and that pair is what flight/1243-b clicks.
           451x470, the same size as the Docking window on purpose: these are the two
           instrument windows that #1253 split apart, and a card and a dial drawn at
           different sizes read as one of them being the minor instrument. instrumentRadius()
           takes the largest square the window leaves, which measures 204 px of radius here
           -- height-limited (470 - the one row of words above it - padding, halved) against
           217 from the width -- against the docking ring's ~200.
           The previous 320x290 was sized to stay out of the left column's way: anchored at
           y=300 it ended at 590, just clear of the Orbital Map's window, which starts at
           592 at 1920x1080 (BottomLeft, 480x480, its first chrome row registering at 620 and
           its box bottoming at 1072). At 470 tall this window runs 300..770 and covers the
           map's top 178 px, and that overlap is taken rather than fixed: coming down to a
           strip and watching an orbital map are different phases of one flight, nobody reads
           both at once, and the player either closes one or accepts the clutter. The
           overlaps this file objects to elsewhere -- W_DeltaV, and the MiddleLeft placement
           rejected above -- differ in kind: there one window hides a control the other one
           needs, in a pair used at the same moment.
           The card grows with the window and the roll scale is ruled on that square's BEZEL
           rather than costing extra height, so nothing about the readouts above it changes.
           Declared rather than content-fit for the measured reason recorded on W_Dock
           above: the fit is ONE-SHOT (ui.h:264-268), so this window would size itself
           to whichever refusal happened to be up the frame it appeared -- "no landing
           target picked", "you are standing on the strip" and "that strip is on another
           world" are three different widths -- and the instrument would arrive later,
           below the fold.
           Closed by default: with no ground site selected there is nothing to fly. Not in
           the Windows panel either (#1253): like Docking's, its checkbox is the TARGET
           window's, beside the Porkchop one -- the strip it reads is picked there. */
        .name = "HSI", .label = "HSI",
        .opts = { .slot = ui::Slot::TopLeft, .below = "Surface",
                  .initial_size = ImVec2(451.0f, 470.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Persistent, .inList = false,
    },
    // --- title -----------------------------------------------------------
    [W_TitleMenu] = {
        .name = "Title Menu", .label = "Title Menu",
        .opts = { .slot = ui::Slot::Center, .fixed = true, .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_NewGame] = {
        .name = "New Game", .label = "New Game",
        // Docked right so the two do not stack.
        // 280 -> 380 (#1378): the sheet gained a second difficulty row and at 280 its
        // Start button fell outside the frame. The seed is DPI-scaled now
        // (ui.h Manager::seed_scale), so 380 means 380 reference rows at every
        // "Apply DPI", and capToWorkArea keeps a huge DPI on the screen with a
        // scrollbar instead of below it.
        .opts = { .slot = ui::Slot::Center, .right_of = "Title Menu",
                  .initial_size = ImVec2(400.0f, 380.0f),
                  .size_cb = &capToWorkArea,
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },
    [W_Readme] = {
        .name = "Readme", .label = "Readme",
        // 520 -> 620 (2026_11_05 UI pass): the title screen opens this one, and at
        // 520 the bottom of the text sat under the fold on a 900 px screen.
        .opts = { .slot = ui::Slot::Center, .left_of = "Title Menu",
                  .initial_size = ImVec2(470.0f, 620.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },

    // --- space center hub ------------------------------------------------
    [W_SpaceCenterMenu] = {
        .name = "Game Menu", .label = "Game Menu",
        .opts = { .slot = ui::Slot::Center, .fixed = true, .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_FlightSummary] = {
        .name = "Flight Summary", .label = "Flight Summary",
        // Recover Vessel's dialog; docked right so it does not stack.
        .opts = { .slot = ui::Slot::Center, .right_of = "Game Menu",
                  .initial_size = ImVec2(475.0f, 355.0f),
                  .closable = true, .default_open = false },
        .role = WinRole::Transient, .inList = false,
    },

    [W_SpaceCenterTopBar] = {
        .name = "Space Center TopBar", .label = "Space Center TopBar",
        // TAB hides it; no row in the Windows panel.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Chrome, .inList = false,
    },

    // --- tracking station ------------------------------------------------
    [W_TrackingMap] = {
        .name = "Tracking Map", .label = "Tracking Map",
        // Root: the map IS the Tracking Station view. drawTrackingMap overrides
        // these options per frame.
        .opts = { .slot = ui::Slot::TopLeft, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoDecoration },
        .role = WinRole::Root, .inList = false,
    },
    [W_TrackingShipList] = {
        .name = "Tracking Ship List", .label = "Tracking Ship List",
        .opts = { .slot = ui::Slot::TopRight, .closable = true,
                  .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    // --- research lab ----------------------------------------------------
    [W_ResearchLab] = {
        .name = "Research Lab", .label = "Research Lab",
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(545.0f, 520.0f),
                  .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    [W_ResearchAtlas] = {
        .name = "System Atlas", .label = "System Atlas",
        // Same width as the lab; the slot anchor gives its vertical center.
        .opts = { .slot = ui::Slot::MiddleLeft, .right_of = "Research Lab",
                  .initial_size = ImVec2(545.0f, 520.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    // --- staff lounge ----------------------------------------------------
    [W_StaffLounge] = {
        .name = "Staff Lounge", .label = "Staff Lounge",
        .opts = { .slot = ui::Slot::MiddleLeft, .initial_size = ImVec2(545.0f, 520.0f),
                  .default_open = true },
        .role = WinRole::Root, .inList = false,
    },
    // --- editor ----------------------------------------------------------
    [W_VabTopBar] = {
        .name = "VAB TopBar", .label = "VAB TopBar",
        // Core editor chrome, so open by default.
        .opts = { .slot = ui::Slot::TopCenter, .fixed = true, .default_open = true,
                  .flags = ImGuiWindowFlags_NoTitleBar },
        .role = WinRole::Chrome, .inList = false,
    },
    [W_Staging] = {
        .name = "Staging", .label = "Staging",
        /* The ladder (#1022): a rung per label, the parts that answer at each, and a step
           button per row. Slim and tall because it reads as the rocket -- the first press
           is the bottom rung -- and the part column is one name wide. BottomCenter keeps it
           clear of the VAB panel (top-left), the Palette (top-right) and Delta-v (bottom-left). */
        .opts = { .slot = ui::Slot::BottomCenter, .initial_size = ImVec2(300.0f, 430.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
    [W_DeltaV] = {
        .name = "Delta-v table", .label = "Delta-v table",
        // Cost only: five columns plus the total and the legend. The ladder that used to
        // share this window moved to W_Staging (#1022), which is why the height came back
        // down towards the pre-#1011 280. 290 rather than 300 because the raw "VAB" panel
        // ends at y=418 and this slot starts at y=412 at 1280x720: at 300 the two chrome
        // rectangles overlap by 6 px, which reads as one window with a notch out of it.
        .opts = { .slot = ui::Slot::BottomLeft, .initial_size = ImVec2(460.0f, 290.0f),
                  .closable = true, .default_open = true },
        .role = WinRole::Persistent, .inList = false,
    },
};
#pragma GCC diagnostic pop

// --- the per-scene sets ----------------------------------------------------
// A window may be in several sets but has exactly one WinDef, so the sets
// cannot disagree about its layout.

static const Win kFlightWinIds[] = {
    W_Hud, W_Windows, W_Orbital, W_Surface, W_Resources, W_OrbitalMap,
    W_SurfaceMap, W_VesselInfo, W_Systems, W_ShipList, W_Autopilot, W_Guidance,
    W_Target,
    W_Porkchop,
    // #972: in the list and drawn in flight. Unlike Telemetry -- a debug surface,
    // F2 only -- this is the window for the flight the player just flew.
    W_Recorder,
    // #1026: consulted while maneuvering, so in the list and drawn in flight.
    W_Dock,
    // #1253: split off the Dock/HLS panel, so drawn in flight as its own window. Not in
    // the Windows panel: both instrument switches live on the Target window, where the
    // thing they read is picked.
    W_Hsi,
    W_Settings, W_Controls, W_Debug, W_Telemetry, W_SaveLoad,
};
// The set, not a guard in each window's body, is what hides the flight
// readouts here.
static const Win kTitleWinIds[] = {
    W_TitleMenu, W_Readme, W_NewGame, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
// The VAB has no menu of its own.
static const Win kVabWinIds[] = {
    W_VabTopBar, W_Staging, W_DeltaV, W_Settings, W_Controls, W_Debug, W_SaveLoad,
};
// No flight readouts -- the top bar is career state, not a vessel's.
static const Win kSpaceCenterWinIds[] = {
    W_SpaceCenterMenu, W_SpaceCenterTopBar, W_FlightSummary, W_Settings,
    W_Controls, W_Debug, W_SaveLoad,
};
// The map + ship list are copies of the flight windows, free to diverge.
static const Win kTrackingWinIds[] = {
    W_TrackingMap, W_TrackingShipList, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
static const Win kResearchWinIds[] = {
    W_ResearchLab, W_ResearchAtlas, W_Settings, W_Controls, W_Debug,
    W_SaveLoad,
};
static const Win kStaffLoungeWinIds[] = {
    W_StaffLounge, W_Settings, W_Controls, W_Debug, W_SaveLoad,
};

const WinSet kFlightWins = { kFlightWinIds, sizeof(kFlightWinIds) / sizeof(Win) };
const WinSet kTitleWins  = { kTitleWinIds,  sizeof(kTitleWinIds)  / sizeof(Win) };
const WinSet kVabWins    = { kVabWinIds,    sizeof(kVabWinIds)    / sizeof(Win) };
const WinSet kSpaceCenterWins = { kSpaceCenterWinIds,
                                  sizeof(kSpaceCenterWinIds) / sizeof(Win) };
const WinSet kTrackingWins = { kTrackingWinIds,
                               sizeof(kTrackingWinIds) / sizeof(Win) };
const WinSet kResearchWins = { kResearchWinIds,
                               sizeof(kResearchWinIds) / sizeof(Win) };
const WinSet kStaffLoungeWins = { kStaffLoungeWinIds,
                                  sizeof(kStaffLoungeWinIds) / sizeof(Win) };

bool winInScene(const Game &g, Win w) {
    const WinSet &set = curScene(g).wins;
    for(size_t i = 0; i < set.n; i++) {
        if(set.ids[i] == w) { return true; }
    }
    return false;
}

bool hiddenByTab(const Game &g, Win w) {
    return !g.ui_visible && kWins[w].role != WinRole::Root;
}

bool winOpen(Win w) { return ui::IsOpen(kWins[w].name); }

void setWinOpen(Win w, bool open) { ui::SetOpen(kWins[w].name, open); }
